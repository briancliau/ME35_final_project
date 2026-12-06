# main.py - RC CAR ESP32 (MicroPython). Your team's listener code + the marble list.
# Keep these on the board next to it (unchanged): BLE_CEEO.py (Chris Rogers' library), servo.py
#
# 1. DRIVING (your team's code): the car is the BLE "listener" (central) and connects to the
#    joystick controller ("yeller", NAME below). The controller sends one JSON line per change:
#        {"jx":..,"jy":..,"ty":..,"c":0/1,"o":0/1}
#    jx/jy = drive joystick (-100..100), ty = tilt joystick, c = close-scoop button, o = open-scoop button.
#    (The listener used "x"/"y" but the yeller sends "jx"/"jy": both are accepted now.)
# 2. SCOOP + TILT: the servos never jump. They move toward their target at SCOOP_DEG_PER_S /
#    TILT_DEG_PER_S so the marbles don't fly out.
#       c pressed -> scoop goes to SCOOP_CLOSED,  o pressed -> SCOOP_OPEN
#       tilt stick held up -> shelf slowly rises toward the top (servo1 0),
#       held down -> shelf lowers toward the ground (servo1 100); it stays where you leave it
# 3. MARBLE LIST: at the same time the car advertises as "RC-CAR" so the laptop
#    (mission_control.py) can connect and write "Q rgkb.." = marbles still needed.
#       LED 0 = marble to put in the loading zone NOW, LED 1 = the one after.
#       red/green/blue as themselves, BLACK marble = WHITE, ? (zone color unknown) = dim yellow.
#
# Press button 34 to start (as before). If the controller disconnects, the car stops and
# looks for it again.

import time
import json
import bluetooth
import neopixel
from machine import Pin, PWM
from time import ticks_ms, ticks_diff

from BLE_CEEO import Listen
import servo

# =====================================================================
# SETTINGS
# =====================================================================
NAME = "Rachel"              # must match the yeller's (controller's) name

# ---------- Driving (your team's values) ----------
FORWARD_SPEED = 0.8          # 1.0 = full speed
REVERSE_SPEED = 0.8
LEFT_DIR_PIN, LEFT_PWM_PIN = 14, 27
RIGHT_DIR_PIN, RIGHT_PWM_PIN = 13, 12
CONTROLLER_TIMEOUT_MS = 0    # >0: stop if no message for this long. 0 = off (the yeller only
                             # sends when the stick moves, so a held stick sends nothing)

# ---------- Servos (reference angles from your test script) ----------
TILT_PIN = 4                 # servo1
LEFT_SCOOP_PIN = 18          # servo2
RIGHT_SCOOP_PIN = 19         # servo3
SCOOP_OPEN = (85, 0)         # (left = servo2, right = servo3) degrees
SCOOP_CLOSED = (0, 85)
SCOOP_DEG_PER_S = 60         # how fast the scoop moves (85 deg takes ~1.4 s). Lower = gentler
TILT_START = 0               # top shelf starts at the top
TILT_UP_DEG = 0              # servo1 angle with the shelf at the top
TILT_DOWN_DEG = 100          # servo1 angle with the shelf down at the ground
TILT_DEG_PER_S = 30          # tilt speed with the tilt stick fully pushed
TILT_DEADZONE = 20           # tilt stick within +-20 = hold still

# ---------- NeoPixels / marble list ----------
NEO_PIN = 15
NEO_COUNT = 2
BRIGHTNESS = 0.3
LIST_NAME = "RC-CAR"         # must match RCCAR_NAME in mission_control.py
LIST_SERVICE_UUID = "6e0a0301-0000-4c0e-9c52-0d1c5a7a0001"
LIST_CMD_UUID = "6e0a0302-0000-4c0e-9c52-0d1c5a7a0001"
LIST_COLORS = {
    "r": (255, 0, 0),
    "g": (0, 255, 0),
    "b": (0, 0, 255),
    "k": (255, 255, 255),    # black marble shown as white
    "?": (80, 60, 0),
}
LOOP_MS = 20
# =====================================================================

OFF = (0, 0, 0)

# ---------------------------------------------------------------------
# Motors (your team's drive(): direction pin + PWM, PWM inverted in reverse)
# ---------------------------------------------------------------------
left_pin = Pin(LEFT_DIR_PIN, Pin.OUT, value=0)
right_pin = Pin(RIGHT_DIR_PIN, Pin.OUT, value=0)
left_pwm = PWM(Pin(LEFT_PWM_PIN), freq=20000, duty_u16=0)
right_pwm = PWM(Pin(RIGHT_PWM_PIN), freq=20000, duty_u16=0)


def drive(left, right):
    for pin, pwm, s in ((left_pin, left_pwm, left), (right_pin, right_pwm, right)):
        s = max(-1.0, min(1.0, s))
        duty = int(abs(s) * 65535)
        pin.value(1 if s < 0 else 0)
        pwm.duty_u16(65535 - duty if s < 0 else duty)   # reverse: PWM is inverted on this driver


def stop():
    left_pwm.duty_u16(0)
    right_pwm.duty_u16(0)
    left_pin.value(0)
    right_pin.value(0)


def drive_from_stick(x, y):
    if x == 0 and y == 0:
        stop()
        return
    limit = REVERSE_SPEED if y < 0 else FORWARD_SPEED
    throttle = y / 100 * limit
    turn = x / 100 * FORWARD_SPEED
    drive(throttle + turn, throttle - turn)


stop()

# ---------------------------------------------------------------------
# Servos that move slowly toward a target
# ---------------------------------------------------------------------
class SlowServo:
    def __init__(self, pin, start):
        self.s = servo.Servo(Pin(pin))
        self.angle = float(start)
        self.target = float(start)
        self._write()

    def _write(self):
        # same mapping as servo.write_angle, but keeps the fraction for smooth steps
        us = self.s.min_us + (self.s.max_us - self.s.min_us) * self.angle / self.s.angle
        self.s.write_us(int(us))

    def update(self, deg_per_s, dt_ms):
        if self.angle == self.target:
            return
        step = deg_per_s * dt_ms / 1000
        d = self.target - self.angle
        self.angle = self.target if abs(d) <= step else self.angle + (step if d > 0 else -step)
        self._write()


tilt = SlowServo(TILT_PIN, TILT_START)
left_scoop = SlowServo(LEFT_SCOOP_PIN, SCOOP_OPEN[0])
right_scoop = SlowServo(RIGHT_SCOOP_PIN, SCOOP_OPEN[1])


def set_scoop(pose):
    left_scoop.target, right_scoop.target = float(pose[0]), float(pose[1])


def update_servos(tilt_stick, dt_ms):
    if abs(tilt_stick) > TILT_DEADZONE:                 # hold the stick = keep tilting
        # stick up (+) moves toward TILT_UP_DEG, stick down (-) toward TILT_DOWN_DEG
        toward_down = 1 if TILT_DOWN_DEG > TILT_UP_DEG else -1
        t = tilt.target - toward_down * TILT_DEG_PER_S * (tilt_stick / 100) * dt_ms / 1000
        lo, hi = min(TILT_UP_DEG, TILT_DOWN_DEG), max(TILT_UP_DEG, TILT_DOWN_DEG)
        tilt.target = max(lo, min(hi, t))
    tilt.update(TILT_DEG_PER_S, dt_ms)
    left_scoop.update(SCOOP_DEG_PER_S, dt_ms)
    right_scoop.update(SCOOP_DEG_PER_S, dt_ms)


# ---------------------------------------------------------------------
# NeoPixels
# ---------------------------------------------------------------------
np = neopixel.NeoPixel(Pin(NEO_PIN), NEO_COUNT)


def show(colors):
    for i in range(NEO_COUNT):
        np[i] = tuple(int(c * BRIGHTNESS) for c in colors[i])
    np.write()


def flash_connected():
    for _ in range(2):
        show([(0, 200, 0)] * NEO_COUNT)
        time.sleep_ms(150)
        show([OFF] * NEO_COUNT)
        time.sleep_ms(150)


# ---------------------------------------------------------------------
# BLE: central to the controller (BLE_CEEO.Listen) AND peripheral for the laptop's list,
# on the same radio. Events 1-3 (a central connecting to US) are the laptop; the rest go
# to Listen as before.
# ---------------------------------------------------------------------
_IRQ_CENTRAL_CONNECT = 1
_IRQ_CENTRAL_DISCONNECT = 2
_IRQ_GATTS_WRITE = 3


class CarBLE(Listen):
    def __init__(self, name):
        super().__init__(name, verbose=False)
        service = (bluetooth.UUID(LIST_SERVICE_UUID),
                   ((bluetooth.UUID(LIST_CMD_UUID), 0x0008 | 0x0004),))   # write / write no response
        ((self.h_list,),) = self._ble.gatts_register_services((service,))
        self._ble.gatts_set_buffer(self.h_list, 64)
        self.marbles = None          # None = no list from the laptop yet
        self.list_changed = False
        self.laptop = None

    def advertise_list(self):
        n = LIST_NAME.encode()
        self._ble.gap_advertise(100000, adv_data=b"\x02\x01\x06" + bytes((len(n) + 1, 0x09)) + n)

    def _irq(self, event, data):
        if event == _IRQ_CENTRAL_CONNECT:
            self.laptop = data[0]
            print("Laptop connected (marble list)")
        elif event == _IRQ_CENTRAL_DISCONNECT:
            self.laptop = None
            print("Laptop disconnected")
            self.advertise_list()
        elif event == _IRQ_GATTS_WRITE:
            if data[1] == self.h_list:
                text = bytes(self._ble.gatts_read(self.h_list)).decode().strip()
                if text.startswith("Q"):
                    self.marbles = text[1:].strip()
                    self.list_changed = True
        else:
            super()._irq(event, data)


# ---------------------------------------------------------------------
# Controller messages (kept short: the IRQ only stores numbers)
# ---------------------------------------------------------------------
buffer = b""
joy_x = joy_y = tilt_y = 0
close_btn = open_btn = 0
last_msg = ticks_ms()


def parse_line(line):
    """One JSON line from the controller -> updates the globals."""
    global joy_x, joy_y, tilt_y, close_btn, open_btn, last_msg
    msg = json.loads(line)
    joy_x = int(msg.get("jx", msg.get("x", 0)))
    joy_y = int(msg.get("jy", msg.get("y", 0)))
    tilt_y = int(msg.get("ty", 0))
    close_btn = int(msg.get("c", 0))
    open_btn = int(msg.get("o", 0))
    last_msg = ticks_ms()


def callback(data):
    global buffer
    buffer += data
    while b"\n" in buffer:
        line, buffer = buffer.split(b"\n", 1)
        try:
            parse_line(line.decode())
        except Exception as e:
            print("bad message:", line, e)


def list_colors(marbles):
    return [LIST_COLORS.get(marbles[i], OFF) if i < len(marbles) else OFF for i in range(NEO_COUNT)]


def refresh_leds(p):
    if p.marbles is not None:
        show(list_colors(p.marbles))
        print("Load next:", p.marbles[:1] or "nothing", "| then:", p.marbles[1:2] or "-")


# ---------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------
def wait_start_button():
    start_btn = Pin(34, Pin.IN)
    idle = start_btn.value()                 # level when NOT pressed (don't hold it at power-up)
    print("Waiting for button 34 to start...")
    while start_btn.value() == idle:
        time.sleep_ms(10)
    while start_btn.value() != idle:
        time.sleep_ms(10)
    print("Starting!")


def run(p):
    global joy_x, joy_y
    last = ticks_ms()
    while p.is_connected:
        now = ticks_ms()
        dt = ticks_diff(now, last)
        last = now
        if CONTROLLER_TIMEOUT_MS and ticks_diff(now, last_msg) > CONTROLLER_TIMEOUT_MS:
            joy_x = joy_y = 0
        drive_from_stick(joy_x, joy_y)
        if close_btn:
            set_scoop(SCOOP_CLOSED)
        elif open_btn:
            set_scoop(SCOOP_OPEN)
        update_servos(tilt_y, dt)
        if p.list_changed:
            p.list_changed = False
            refresh_leds(p)
        time.sleep_ms(LOOP_MS)


def main():
    show([OFF] * NEO_COUNT)
    wait_start_button()
    p = CarBLE(NAME)
    p.callback = callback
    p.advertise_list()                       # the laptop can connect any time
    try:
        while True:
            print("Looking for", NAME, "...")
            if p.connect_up():
                flash_connected()
                refresh_leds(p)
                print("Connected")
                run(p)
                print("Lost connection")
            stop()
            p.advertise_list()               # make sure the laptop can still find us
            time.sleep_ms(500)
    finally:
        stop()
        show([OFF] * NEO_COUNT)
        p.disconnect()


main()
