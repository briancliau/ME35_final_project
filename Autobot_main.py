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
#   * Drops the marble with a servo (DROP_SERVO_PIN).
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
MQTT_RETRY_MS = 3000

# ---------- Motors (same as robot.py) ----------
LEFT_PIN_A, LEFT_PIN_B = 14, 27
RIGHT_PIN_A, RIGHT_PIN_B = 12, 13
LEFT_REVERSED = False
RIGHT_REVERSED = False
PWM_FREQ_HZ = 1000
MAX_SPEED_PERCENT = 100
DRIVE_TIMEOUT_MS = 500       # stop if no drive packet for this long
DRIVE_UPDATE_MS = 20

# ---------- Marble drop servo ----------
DROP_SERVO_PIN = 18          # GUESS: any free pin (not 12/13/14/27, 15, 21/22)
SERVO_CLOSED_DEG = 0         # holds the marble
SERVO_OPEN_DEG = 90          # lets it roll out
DROP_OPEN_MS = 800           # how long the gate stays open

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
# Motors and servo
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


servo = PWM(Pin(DROP_SERVO_PIN), freq=50)


def servo_deg(deg):
    # 0.5 ms .. 2.5 ms pulse over a 20 ms period
    us = 500 + int(2000 * max(0, min(180, deg)) / 180)
    servo.duty_u16(us * 65535 // 20000)


servo_deg(SERVO_CLOSED_DEG)


async def drop():
    global led_override
    stop_motors()
    led_override = (160, 0, 255)
    servo_deg(SERVO_OPEN_DEG)
    await asyncio.sleep_ms(DROP_OPEN_MS)
    servo_deg(SERVO_CLOSED_DEG)
    await asyncio.sleep_ms(300)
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


async def mqtt_task(mission):
    """Get the zone colors over MQTT, then hang up."""
    if secrets is None:
        print("No secrets.py: skipping MQTT. Start the laptop with --zones (e.g. --zones rkb).")
        return
    try:
        from umqtt.simple import MQTTClient
    except ImportError:
        print("umqtt.simple is not on this board: skipping MQTT. Use --zones on the laptop.")
        return
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    client_id = "autobot_" + ubinascii.hexlify(machine.unique_id()).decode()

    def on_msg(topic, msg):
        text = msg.decode()
        print("MQTT", topic, text)
        zones = parse_zone_message(text)
        if zones:
            mission.set_zones(zones)
        else:
            print("could not read zone colors from:", text)

    while len(mission.zones) < 3:
        client = None
        try:
            if not wlan.isconnected():
                wlan.connect(secrets.SSID, secrets.PWD)
                for _ in range(100):
                    if wlan.isconnected():
                        break
                    await asyncio.sleep_ms(100)
                if not wlan.isconnected():
                    raise OSError("no Wi-Fi")
            stop_motors()        # connect() blocks for a moment: don't drive blind
            client = MQTTClient(client_id, secrets.mqtt_url, secrets.port, keepalive=30)
            client.set_callback(on_msg)
            client.connect()
            client.subscribe(ZONE_TOPIC)
            print("MQTT connected, waiting for", ZONE_TOPIC)
            last_ping = ticks_ms()
            while len(mission.zones) < 3:
                client.check_msg()
                if ticks_diff(ticks_ms(), last_ping) > 10000:
                    client.ping()
                    last_ping = ticks_ms()
                await asyncio.sleep_ms(100)
        except Exception as e:
            print("MQTT:", e)
            await asyncio.sleep_ms(MQTT_RETRY_MS)
        finally:
            if client:
                try:
                    client.disconnect()
                except Exception:
                    pass
    print("zone colors known, MQTT closed")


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
    #asyncio.create_task(drive_task(link))
    #asyncio.create_task(cmd_task(link, mission))
    #asyncio.create_task(mqtt_task(mission))
    #asyncio.create_task(status_led_task(mission))
    if PRINT_CAMERA:
        asyncio.create_task(camera_print_task(eye))
    while True:
        await asyncio.sleep(1)


try:
    asyncio.run(main())
finally:
    stop_motors()
    asyncio.new_event_loop()
