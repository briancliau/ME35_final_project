# main.py - AUTOBOT ESP32 (MicroPython). Copy to the board together with:
#   mission.py      (the job: which marble goes where)
#   marble_eye.py   (reads the OpenMV camera over I2C)
#   dispenser.py    (marble dispenser DC motor + encoder, SlotDispenser = one marble per step)
#   chutes.py       (how far to turn for each drawing-corner chute)
#   buzzer.py       (sounds on GPIO 23)
#   secrets.py      (SSID, PWD, mqtt_url, port - same file as the RC car)
#
# What it does
#   * Bluetooth LE peripheral "AUTOBOT". The laptop (mission_control.py) connects and
#     - writes 2 signed bytes steer, throttle to DRIVE (same as robot.py),
#     - writes text commands to CMD ("L ...", "GO", "A ...", "T OK", "Z ..."), see mission.py,
#     - gets text notifications from STATUS ("READY", "OK ...", "T R", "T B", "Q ...", "M ...").
#   * The laptop drives it to each stop. There the camera checks the marble at the dispenser:
#     right color -> dispense, say "OK <place>", wait for the next drive;
#     wrong color -> ask the laptop to turn it 90 deg right ("T R"), dispense the wrong
#     marble out of the zone, ask to be turned back ("T B"), check the next marble.
#   * Wi-Fi + MQTT: subscribes to ZONE_TOPIC to learn which color goes in zones A, B, C.
#     Once it has the colors it disconnects from MQTT (it no longer needs it).
#   * Reads the marble color from the OpenMV camera (I2C, marble_eye.py) before every drop.
#   * Rotary dispenser (dispenser.SlotDispenser, same as dispense_check_buzzer.py): one
#     step = one slot = one marble. PRESPIN_STEPS steps on "GO" to line it up.
#   * At the drawing corner it can turn to each chute before dropping (chutes.py,
#     only if chutes.USE_IN_MISSION = True). Tune that with drop_test.py.
#
# Board LED: green forward, red reverse, blue/white turning (as robot.py),
#            yellow = waiting for GO (load me), purple = checking / dispensing,
#            orange = waiting for the laptop to turn me (reject).
 
# Silence the buzzer (GPIO 23) FIRST: an un-set pin lets it buzz, e.g. while an error
# further down is being printed.
from machine import Pin, PWM
try:
    import buzzer                  # sets GPIO 23 to PWM with duty 0 = quiet
except Exception as _e:
    print("buzzer.py missing or broken:", _e)
    buzzer = None
    try:
        PWM(Pin(23), freq=1000, duty_u16=0)
    except Exception:
        pass
 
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
from dispenser import SlotDispenser
import chutes                  # per-chute turning at the drawing corner (tune with drop_test.py)
 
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
MQTT_ENABLED = False         # False = no Wi-Fi at all (give zones with --zones on the laptop).
                             # Set True for the real run (zone colors from Milan's MQTT message).
                             # Wi-Fi and Bluetooth share one radio on the ESP32: if the laptop
                             # link keeps dropping, test with False first.
MQTT_RETRY_MS = 3000
MQTT_MAX_TRIES = 5           # give up (and turn Wi-Fi off) after this many failed tries
 
# ---------- Motors (same as aruco/robot.py, tested with aruco_debug.py 2026-12-07) ----------
LEFT_PIN_A, LEFT_PIN_B = 12, 13
RIGHT_PIN_A, RIGHT_PIN_B = 14, 27
LEFT_REVERSED = True
RIGHT_REVERSED = False
PWM_FREQ_HZ = 1000
MAX_SPEED_PERCENT = 100
KICK_BELOW = 38              # a wheel starting from a stop below this %: kick it first. The left
KICK_PCT = 45                # wheel sticks at ~32-35 % from a standstill (measured 2026-12-11),
KICK_MS = 60                 # but keeps turning at lower power once it's moving
DRIVE_TIMEOUT_MS = 500       # stop if no drive packet for this long
DRIVE_UPDATE_MS = 20
 
# ---------- Marble dispenser: rotary, DC motor + encoder (dispense_check_buzzer.py values) ----------
DISP_M1, DISP_M2 = 18, 19    # L298N inputs (Brian's wiring, 2026-12-07)
DISP_ENC_A, DISP_ENC_B = 32, 33
DISP_FREQ_HZ = 1000          # was 50: smoother motor, steadier stops
DISP_SPEED = 50
DISP_OUT_DIRECTION = 0       # 0 = pushes OUT with the L298N wiring
DISP_COUNTS_SIGN = -1        # encoder counts DOWN while dispensing (measured 2026-12-11)
DISP_COUNTS = 645            # encoder counts per marble slot
DISP_TIMEOUT_MS = 6000       # room for a stall boost + nudge
DISP_START_LEAD = 130        # how far it coasts after the motor is cut (measured loaded; it keeps learning)
DISP_FIX_SPEED = 70
PRESPIN_STEPS = 4            # steps on "GO" to load the chamber (one slot is already full)
BETWEEN_MS = 800             # pause after each step (marble rolls off, the next one settles)
 
# ---------- Marble check ----------
MIN_VOTES = 6                # camera votes (of 9) needed to trust the color
SETTLE_MS = 600              # same answer for this long = trust it
NO_MARBLE_MS = 10000         # camera can't name a color this long -> "unknown" (rejected)
REJECT_UNKNOWN = True        # True = an unreadable marble is thrown out like a wrong one
MAX_EMPTY_STEPS = 12         # empty slots in a row -> out of marbles, ask the laptop for a reload
 
# ---------- Throwing out a wrong marble ----------
REJECT_TURN = "laptop"       # "laptop": the overhead camera turns me 90 deg right and back (closed loop)
                             # "timed":  turn by time on my own (REJECT_TURN_MS, no camera check)
                             # "none":   no turn (wrong marbles would land in the zone!)
REJECT_TURN_MS = 600         # "timed" mode / fallback: right turn time for ~90 deg (TUNE)
REJECT_TURN_SPEED = 40
TURN_TIMEOUT_MS = 20000      # no "T OK" from the laptop in this time -> timed turn instead
USE_BUZZER = True
 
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
        self.cur = 0
        self.kick_until = None

    def set(self, speed):
        speed = max(-100, min(100, int(speed)))
        now = time.ticks_ms()
        if speed == 0:
            self.kick_until = None
        elif (self.cur == 0 or (self.cur > 0) != (speed > 0)) and abs(speed) < KICK_BELOW:
            self.kick_until = time.ticks_add(now, KICK_MS)     # starting / reversing slowly: kick
        self.cur = speed
        if speed and self.kick_until is not None and time.ticks_diff(self.kick_until, now) > 0:
            speed = KICK_PCT if speed > 0 else -KICK_PCT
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
# Dispenser (dispenser.SlotDispenser) + turning to the drawing chutes (chutes.py)
# ---------------------------------------------------------------------
dispenser = SlotDispenser(DISP_M1, DISP_M2, DISP_ENC_A, DISP_ENC_B, freq=DISP_FREQ_HZ,
                          speed=DISP_SPEED, out_direction=DISP_OUT_DIRECTION, counts=DISP_COUNTS,
                          timeout_ms=DISP_TIMEOUT_MS, start_lead=DISP_START_LEAD,
                          fix_speed=DISP_FIX_SPEED, counts_sign=DISP_COUNTS_SIGN)
wheels_busy = False          # True while the robot turns itself (chutes / timed reject turn)
 
if not USE_BUZZER:
    buzzer = None
 
 
def set_wheels(left, right):
    left_motor.set(left)
    right_motor.set(right)
 
 
async def step():
    """One dispenser slot (the marble the camera sees comes out)."""
    stop_motors()
    return await dispenser.step()
 
 
async def dispense(place):
    """Dispense the RIGHT marble. With chutes.USE_IN_MISSION and place "DRAW n": turn to
    chute n first (chutes.py), dispense, then turn back (if chutes.RETURN_AFTER_DROP)."""
    global wheels_busy
    stop_motors()
    lane = chutes.lane_of(place) if chutes.USE_IN_MISSION else None
    wheels_busy = True
    try:
        if lane:
            print("turning to chute", lane, chutes.CHUTES[lane])
            await chutes.go_to_chute(lane, set_wheels)
        ok = await dispenser.step()
        if lane and chutes.RETURN_AFTER_DROP:
            await chutes.back_from_chute(lane, set_wheels)
        return ok
    finally:
        stop_motors()
        wheels_busy = False
 
 
async def timed_turn(direction):
    """Turn ~90 deg right ("R") or back left ("B") by time, without the camera."""
    global wheels_busy
    s = REJECT_TURN_SPEED if direction == "R" else -REJECT_TURN_SPEED
    wheels_busy = True
    try:
        set_wheels(s, -s)
        await asyncio.sleep_ms(REJECT_TURN_MS)
    finally:
        stop_motors()
        wheels_busy = False
    await asyncio.sleep_ms(300)
 
 
async def sound(name):
    if buzzer and name in buzzer.SOUNDS:
        await buzzer._run(buzzer.SOUNDS[name])
 
 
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
async def drive_task(link, mission):
    while True:
        timed_out = ticks_diff(ticks_ms(), link.last_cmd) > DRIVE_TIMEOUT_MS
        hold = mission.busy and not mission.turning     # checking / dispensing: stay still
        if wheels_busy:                       # turning itself (chute or timed reject turn)
            set_led(led_override or (0, 0, 0))
        elif link.conn is None or timed_out or hold:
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
            if text.startswith("A ") or text == "GO":
                asyncio.create_task(mission.handle(text))   # long jobs: keep reading "T OK" meanwhile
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
 
 
async def mqtt_task(mission, link):
    """Start the MQTT thread and pass its zone colors to the mission."""
    global _mqtt_done
    if not MQTT_ENABLED:
        print("MQTT_ENABLED = False: no Wi-Fi. Start the laptop with --zones (e.g. --zones rkb).")
        return
    if secrets is None:
        print("No secrets.py: skipping MQTT. Start the laptop with --zones (e.g. --zones rkb).")
        return
    while link.conn is None:          # start Wi-Fi only after the laptop is connected:
        await asyncio.sleep_ms(500)   # Wi-Fi + Bluetooth share one radio
    await asyncio.sleep_ms(2000)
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
    """yellow = waiting for GO, purple = checking/dispensing, orange = waiting for a turn."""
    global led_override
    while True:
        if mission.turning:
            led_override = None                  # laptop is driving: show drive colors
        elif mission.busy:
            led_override = (160, 0, 255)
        elif mission.draw and not mission.loaded and not mission.done:
            led_override = (255, 160, 0)
        else:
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
 
 
async def check_camera(eye):
    for _ in range(10):                      # the camera may still be booting
        if eye.ping():
            print("Camera OK on I2C:", eye.read())
            return
        await asyncio.sleep_ms(500)
    try:
        scan = [hex(a) for a in eye.scan()]
    except Exception as e:
        scan = str(e)
    print("WARNING: camera not answering on I2C. Check: OpenMV script running, "
          "GPIO22-P4 (SCL), GPIO21-P5 (SDA), GND, 4.7k pull-ups. I2C scan:", scan)
 
 
async def main():
    stop_motors()
    link = RobotBLE()                        # Bluetooth FIRST, so the laptop can find us right away
    eye = MarbleEye()
    asyncio.create_task(check_camera(eye))
 
    def read_color():
        return eye.read_color()
 
    mission = Mission(link.send, read_color, step, dispense, sound=sound, timed_turn=timed_turn,
                      min_votes=MIN_VOTES, settle_ms=SETTLE_MS, no_marble_ms=NO_MARBLE_MS,
                      prespin_steps=PRESPIN_STEPS, max_empty_steps=MAX_EMPTY_STEPS,
                      reject_turn=REJECT_TURN, turn_timeout_ms=TURN_TIMEOUT_MS,
                      reject_unknown=REJECT_UNKNOWN, between_ms=BETWEEN_MS)
    asyncio.create_task(drive_task(link, mission))
    asyncio.create_task(cmd_task(link, mission))
    asyncio.create_task(mqtt_task(mission, link))
    asyncio.create_task(status_led_task(mission))
    if PRINT_CAMERA:
        asyncio.create_task(camera_print_task(eye))
    while True:
        await asyncio.sleep(1)
 
 
try:
    asyncio.run(main())
finally:
    stop_motors()
    dispenser.stop()
    if buzzer:
        buzzer.buzzer.duty_u16(0)
    asyncio.new_event_loop()
