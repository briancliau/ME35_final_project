# main.py - AUTOBOT ESP32 (MicroPython). Copy to the board together with:
#   mission.py      (the job: which marble goes where)
#   marble_eye.py   (reads the OpenMV camera over I2C)
#   secrets.py      (SSID, PWD, mqtt_url, port - same file as the RC car)
#
# What it does
#   * Bluetooth LE peripheral "AUTOBOT". The laptop (mission_control.py) connects and
#     - writes 2 signed bytes steer, throttle to DRIVE (same as robot.py),
#     - writes text commands to CMD ("L ...", "A ...", "Z ..."), see mission.py,
#     - gets text notifications from STATUS ("G ...", "Q ...", "M ...").
#   * Wi-Fi + MQTT: subscribes to ZONE_TOPIC to learn which color goes in zones A, B, C.
#     Once it has the colors it disconnects from MQTT (it no longer needs it).
#   * Reads the marble color from the OpenMV camera (I2C, marble_eye.py) before every drop.
#   * Drops the marble with the DC-motor dispenser (encoder): pushes out DISP_COUNTS
#     encoder counts, then back to where it started (like your dc_motor.py charger_out/in).
#
# Board LED: green forward, red reverse, blue/white turning (as robot.py),
#            yellow = waiting for a marble at the loading zone, purple = dropping.

import bluetooth
import struct
import time
import network
import machine
import ubinascii
import neopixel
import uasyncio as asyncio
from machine import Pin, PWM
from time import ticks_ms, ticks_diff

try:
    import secrets                 # SSID, PWD, mqtt_url, port (same file as the RC car)
except ImportError:
    secrets = None                 # no MQTT: give the zone colors with mission_control.py --zones
from marble_eye import MarbleEye
from mission import Mission, parse_zone_message

# =====================================================================
# SETTINGS
# =====================================================================
# ---------- BLE (must match mission_control.py) ----------
DEVICE_NAME = "AUTOBOT"
SERVICE_UUID = "6e0a0201-0000-4c0e-9c52-0d1c5a7a0001"
DRIVE_UUID = "6e0a0202-0000-4c0e-9c52-0d1c5a7a0001"     # laptop -> robot, 2 bytes
CMD_UUID = "6e0a0203-0000-4c0e-9c52-0d1c5a7a0001"       # laptop -> robot, text
STATUS_UUID = "6e0a0204-0000-4c0e-9c52-0d1c5a7a0001"    # robot -> laptop, text (notify)
ADV_INTERVAL_US = 100000

# ---------- MQTT ----------
ZONE_TOPIC = b"ME35/zones"   # GUESS: change to the topic Milan publishes the zone colors on
MQTT_ENABLED = True          # False = no Wi-Fi at all (give zones with --zones on the laptop).
                             # Wi-Fi and Bluetooth share one radio on the ESP32: if the laptop
                             # link keeps dropping, test with False first.
MQTT_RETRY_MS = 3000
MQTT_MAX_TRIES = 5           # give up (and turn Wi-Fi off) after this many failed tries

# ---------- Motors (same as robot.py) ----------
LEFT_PIN_A, LEFT_PIN_B = 14, 27
RIGHT_PIN_A, RIGHT_PIN_B = 12, 13
LEFT_REVERSED = False
RIGHT_REVERSED = False
PWM_FREQ_HZ = 1000
MAX_SPEED_PERCENT = 100
DRIVE_TIMEOUT_MS = 500       # stop if no drive packet for this long
DRIVE_UPDATE_MS = 20

# ---------- Marble dispenser: DC motor with encoder (from dc_motor.py) ----------
# PINS ARE GUESSES: 14/27 + 12/13 drive the wheels and 21/22 are the camera's I2C,
# so the dispenser motor and encoder need other pins. Set them to your wiring.
DISP_M1, DISP_M2 = 25, 26    # motor pins (dc_motor.py: Motor(m1, m2, ...))
DISP_ENC_A, DISP_ENC_B = 34, 35   # encoder pins (34/35 are input-only, fine for an encoder)
DISP_FREQ_HZ = 50            # same as dc_motor.py
DISP_SPEED = 50              # percent, same as dc_motor.py
DISP_OUT_DIRECTION = 0       # dc_motor.py: start(0) pushes OUT (charger_out), start(1) pulls IN
DISP_COUNTS = 6000           # encoder counts out (dc_motor.py: start + 6000)
DISP_PAUSE_MS = 500          # wait at the end so the marble rolls off
DISP_TIMEOUT_MS = 4000       # stop the motor if it hasn't got there in this time (jam / wrong pins)

# ---------- Marble check ----------
MIN_VOTES = 6                # camera votes (of 9) needed to trust the color
SETTLE_MS = 500              # same color for this long = marble is loaded

# ---------- Debug ----------
PRINT_CAMERA = True          # print the color the camera reports over I2C (every second + on change)

# ---------- LED ----------
LED_PIN = 15
LED_COUNT = 4
LED_BRIGHTNESS = 0.2
# =====================================================================

_IRQ_CENTRAL_CONNECT = 1
_IRQ_CENTRAL_DISCONNECT = 2
_IRQ_GATTS_WRITE = 3
_FLAG_READ = 0x0002
_FLAG_WRITE_NO_RESPONSE = 0x0004
_FLAG_WRITE = 0x0008
_FLAG_NOTIFY = 0x0010

# ---------------------------------------------------------------------
# LED
# ---------------------------------------------------------------------
pixels = neopixel.NeoPixel(Pin(LED_PIN), LED_COUNT)
_led = None
led_override = None          # a color here wins over the driving colors


def set_led(color):
    global _led
    if color == _led:
        return
    _led = color
    c = tuple(int(v * LED_BRIGHTNESS) for v in color)
    for i in range(LED_COUNT):
        pixels[i] = c
    pixels.write()


def led_for(throttle, steer):
    if abs(throttle) < 5 and abs(steer) < 5:
        return (0, 0, 0)
    if abs(throttle) >= abs(steer):
        return (0, 255, 0) if throttle > 0 else (255, 0, 0)
    return (255, 255, 255) if steer > 0 else (0, 0, 255)


# ---------------------------------------------------------------------
# Drive motors
# ---------------------------------------------------------------------
class Motor:
    def __init__(self, pin_fwd, pin_bwd, reversed_):
        if reversed_:
            pin_fwd, pin_bwd = pin_bwd, pin_fwd
        self.fwd = PWM(Pin(pin_fwd), freq=PWM_FREQ_HZ, duty_u16=0)
        self.bwd = PWM(Pin(pin_bwd), freq=PWM_FREQ_HZ, duty_u16=0)

    def set(self, speed):
        speed = max(-100, min(100, int(speed)))
        duty = abs(speed) * 65535 // 100
        self.fwd.duty_u16(duty if speed > 0 else 0)
        self.bwd.duty_u16(duty if speed < 0 else 0)


def mix(throttle, steer):
    left = max(-100, min(100, throttle + steer))
    right = max(-100, min(100, throttle - steer))
    return left * MAX_SPEED_PERCENT // 100, right * MAX_SPEED_PERCENT // 100


left_motor = Motor(LEFT_PIN_A, LEFT_PIN_B, LEFT_REVERSED)
right_motor = Motor(RIGHT_PIN_A, RIGHT_PIN_B, RIGHT_REVERSED)


def stop_motors():
    left_motor.set(0)
    right_motor.set(0)


# ---------------------------------------------------------------------
# Dispenser: your dc_motor.py Count + Motor classes
# ---------------------------------------------------------------------
class Count(object):
    def __init__(self, A, B):
        self.A = Pin(A, Pin.IN)
        self.B = Pin(B, Pin.IN)
        self.counter = 0
        self.A.irq(self.cb, Pin.IRQ_FALLING | Pin.IRQ_RISING)
        self.B.irq(self.cb, Pin.IRQ_FALLING | Pin.IRQ_RISING)

    def cb(self, msg):
        other, inc = (self.B, 1) if msg == self.A else (self.A, -1)
        self.counter += -inc if msg.value() != other.value() else inc

    def value(self):
        return self.counter


class DispenserMotor:
    def __init__(self, m1, m2, A, B):
        self.enc = Count(A, B)
        self.M1 = PWM(Pin(m1), freq=DISP_FREQ_HZ, duty_u16=0)
        self.M2 = PWM(Pin(m2), freq=DISP_FREQ_HZ, duty_u16=0)
        self.stop()

    def pos(self):
        return self.enc.value()

    def stop(self):
        self.M1.duty_u16(0)
        self.M2.duty_u16(0)

    def start(self, direction=0, speed=50):
        if direction:
            self.M1.duty_u16(int(speed * 65535 / 100))
            self.M2.duty_u16(0)
        else:
            self.M1.duty_u16(0)
            self.M2.duty_u16(int(speed * 65535 / 100))


dispenser = DispenserMotor(DISP_M1, DISP_M2, DISP_ENC_A, DISP_ENC_B)


async def _run_until(direction, done):
    """Run the dispenser until done() is True or the timeout hits. True = got there."""
    t0 = ticks_ms()
    dispenser.start(direction, DISP_SPEED)
    try:
        while not done():
            if ticks_diff(ticks_ms(), t0) > DISP_TIMEOUT_MS:
                print("dispenser: timeout at", dispenser.pos(), "(jammed, wrong pins, or encoder not counting)")
                return False
            await asyncio.sleep_ms(5)
        return True
    finally:
        dispenser.stop()


async def drop():
    """Push the marble out (DISP_COUNTS), wait, then pull back to the start position.
    Uses >= / <= instead of dc_motor.py's != so it can't run forever if it skips a count.
    Works whichever way the encoder counts."""
    global led_override
    stop_motors()
    led_override = (160, 0, 255)
    start = dispenser.pos()
    out_dir = DISP_OUT_DIRECTION
    await _run_until(out_dir, lambda: abs(dispenser.pos() - start) >= DISP_COUNTS)
    moved = dispenser.pos() - start
    print("dispenser: out", moved, "counts")
    await asyncio.sleep_ms(DISP_PAUSE_MS)
    if moved > 0:
        await _run_until(1 - out_dir, lambda: dispenser.pos() <= start)
    elif moved < 0:
        await _run_until(1 - out_dir, lambda: dispenser.pos() >= start)
    print("dispenser: back at", dispenser.pos(), "(start", start, ")")
    led_override = None


# ---------------------------------------------------------------------
# BLE
# ---------------------------------------------------------------------
class RobotBLE:
    def __init__(self):
        self.ble = bluetooth.BLE()
        self.ble.active(True)
        self.ble.irq(self._irq)
        service = (
            bluetooth.UUID(SERVICE_UUID),
            (
                (bluetooth.UUID(DRIVE_UUID), _FLAG_WRITE | _FLAG_WRITE_NO_RESPONSE),
                (bluetooth.UUID(CMD_UUID), _FLAG_WRITE | _FLAG_WRITE_NO_RESPONSE),
                (bluetooth.UUID(STATUS_UUID), _FLAG_READ | _FLAG_NOTIFY),
            ),
        )
        ((self.h_drive, self.h_cmd, self.h_status),) = self.ble.gatts_register_services((service,))
        self.ble.gatts_set_buffer(self.h_cmd, 64)
        self.ble.gatts_set_buffer(self.h_status, 64)
        self.conn = None
        self.steer = 0
        self.throttle = 0
        self.last_cmd = ticks_ms()
        self.inbox = []
        self._advertise()

    def _advertise(self):
        name = DEVICE_NAME.encode()
        payload = b"\x02\x01\x06" + bytes((len(name) + 1, 0x09)) + name
        self.ble.gap_advertise(ADV_INTERVAL_US, adv_data=payload)
        print("Advertising as", DEVICE_NAME)

    def _irq(self, event, data):
        if event == _IRQ_CENTRAL_CONNECT:
            self.conn = data[0]
            self.steer = self.throttle = 0
            self.last_cmd = ticks_ms()
            print("Laptop connected")
        elif event == _IRQ_CENTRAL_DISCONNECT:
            self.conn = None
            self.steer = self.throttle = 0
            print("Laptop disconnected - motors stopped")
            self._advertise()
        elif event == _IRQ_GATTS_WRITE:
            handle = data[1]
            raw = self.ble.gatts_read(handle)
            if handle == self.h_drive and len(raw) >= 2:
                self.steer, self.throttle = struct.unpack("<bb", raw[:2])
                self.last_cmd = ticks_ms()
            elif handle == self.h_cmd:
                self.inbox.append(bytes(raw).decode().strip())   # handled in cmd_task, not here

    def send(self, text):
        print(">>", text)
        data = text.encode()[:60]
        self.ble.gatts_write(self.h_status, data)
        if self.conn is not None:
            try:
                self.ble.gatts_notify(self.conn, self.h_status, data)
            except Exception as e:
                print("notify failed:", e)


# ---------------------------------------------------------------------
# Tasks
# ---------------------------------------------------------------------
async def drive_task(link):
    while True:
        timed_out = ticks_diff(ticks_ms(), link.last_cmd) > DRIVE_TIMEOUT_MS
        if link.conn is None or timed_out or led_override is not None:
            stop_motors()
            set_led(led_override or (0, 0, 0))
        else:
            thr, st = link.throttle, link.steer
            l, r = mix(thr, st)
            left_motor.set(l)
            right_motor.set(r)
            set_led(led_for(thr, st))
        await asyncio.sleep_ms(DRIVE_UPDATE_MS)


async def cmd_task(link, mission):
    while True:
        while link.inbox:
            text = link.inbox.pop(0)
            print("<<", text)
            if text.startswith("A "):
                asyncio.create_task(mission.handle(text))   # may wait for a marble
            else:
                await mission.handle(text)
        await asyncio.sleep_ms(20)


# MQTT runs in its OWN THREAD. Wi-Fi and client.connect() block (sometimes for many
# seconds if the broker is slow or unreachable); in the main loop that froze everything
# (driving, Bluetooth, camera prints). The thread only stores the zone colors;
# mqtt_task (below, in the main loop) hands them to the mission.
_mqtt_zones = None
_mqtt_done = False


def mqtt_thread():
    global _mqtt_zones, _mqtt_done
    try:
        from umqtt.simple import MQTTClient
    except ImportError:
        print("umqtt.simple is not on this board: skipping MQTT. Use --zones on the laptop.")
        return
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    client_id = "autobot_" + ubinascii.hexlify(machine.unique_id()).decode()

    def on_msg(topic, msg):
        global _mqtt_zones
        text = msg.decode()
        print("MQTT", topic, text)
        zones = parse_zone_message(text)
        if zones:
            _mqtt_zones = zones
        else:
            print("could not read zone colors from:", text)

    tries = 0
    while not _mqtt_done:
        if tries >= MQTT_MAX_TRIES:
            print("MQTT: giving up after", tries, "tries; Wi-Fi off. Use --zones on the laptop.")
            break
        tries += 1
        client = None
        try:
            if not wlan.isconnected():
                print("MQTT: connecting to Wi-Fi", secrets.SSID)
                wlan.connect(secrets.SSID, secrets.PWD)
                for _ in range(100):
                    if wlan.isconnected():
                        break
                    time.sleep_ms(100)
                if not wlan.isconnected():
                    raise OSError("no Wi-Fi")
            print("MQTT: connecting to broker", secrets.mqtt_url)
            client = MQTTClient(client_id, secrets.mqtt_url, secrets.port, keepalive=30)
            client.set_callback(on_msg)
            client.connect()
            client.subscribe(ZONE_TOPIC)
            print("MQTT connected, waiting for", ZONE_TOPIC)
            tries = 0
            last_ping = ticks_ms()
            while not _mqtt_done:
                client.check_msg()
                if ticks_diff(ticks_ms(), last_ping) > 10000:
                    client.ping()
                    last_ping = ticks_ms()
                time.sleep_ms(100)
        except Exception as e:
            print("MQTT:", e)
            time.sleep_ms(MQTT_RETRY_MS)
        finally:
            if client:
                try:
                    client.disconnect()
                except Exception:
                    pass
    try:
        wlan.disconnect()
        wlan.active(False)          # Wi-Fi off: the radio is all Bluetooth's again
    except Exception:
        pass
    print("MQTT closed, Wi-Fi off")


async def mqtt_task(mission):
    """Start the MQTT thread and pass its zone colors to the mission."""
    global _mqtt_done
    if not MQTT_ENABLED:
        print("MQTT_ENABLED = False: no Wi-Fi. Start the laptop with --zones (e.g. --zones rkb).")
        return
    if secrets is None:
        print("No secrets.py: skipping MQTT. Start the laptop with --zones (e.g. --zones rkb).")
        return
    try:
        import _thread
        _thread.stack_size(16384)
        _thread.start_new_thread(mqtt_thread, ())
    except Exception as e:
        print("Could not start the MQTT thread:", e, "- use --zones on the laptop.")
        return
    while len(mission.zones) < 3:
        if _mqtt_zones:
            mission.set_zones(_mqtt_zones)
        await asyncio.sleep_ms(200)
    _mqtt_done = True                 # zones known (MQTT or laptop): the thread hangs up


async def status_led_task(mission):
    """Yellow while waiting for a marble at the loading zone."""
    global led_override
    while True:
        waiting = mission.busy and mission.carrying is None and mission.last_goto == "LOAD"
        if waiting and led_override is None:
            led_override = (255, 160, 0)
        elif not waiting and led_override == (255, 160, 0):
            led_override = None
        await asyncio.sleep_ms(200)


async def camera_print_task(eye):
    """Show what the camera sends over I2C, so you can see the link working."""
    last, last_t = None, ticks_ms()
    while True:
        s = eye.read()
        if s is None:
            text = "camera: no answer on I2C"
        else:
            text = "camera: %s (%d/9 votes)  LAB %s" % (s["color"], s["votes"], s["lab"])
        key = None if s is None else s["color"]
        if key != last or ticks_diff(ticks_ms(), last_t) > 1000:
            print(text)
            last, last_t = key, ticks_ms()
        await asyncio.sleep_ms(250)


async def main():
    stop_motors()
    eye = MarbleEye()
    for _ in range(10):                      # the camera may still be booting
        if eye.ping():
            print("Camera OK on I2C:", eye.read())
            break
        time.sleep_ms(500)
    else:
        print("WARNING: camera not answering on I2C. Check: OpenMV script running, "
              "GPIO22-P4 (SCL), GPIO21-P5 (SDA), GND, 4.7k pull-ups. I2C scan:",
              [hex(a) for a in eye.scan()])
    link = RobotBLE()

    def read_color():
        return eye.read_color()

    mission = Mission(link.send, read_color, drop, min_votes=MIN_VOTES, settle_ms=SETTLE_MS)
    asyncio.create_task(drive_task(link))
    asyncio.create_task(cmd_task(link, mission))
    asyncio.create_task(mqtt_task(mission))
    asyncio.create_task(status_led_task(mission))
    if PRINT_CAMERA:
        asyncio.create_task(camera_print_task(eye))
    while True:
        await asyncio.sleep(1)


try:
    asyncio.run(main())
finally:
    stop_motors()
    asyncio.new_event_loop()
