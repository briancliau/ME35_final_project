# robot.py - runs on the ROBOT ESP32 (BLE peripheral, MicroPython)
# Copy to the board as main.py (or import it from main.py).
#
# The laptop (aruco_follow.py) connects over BLE and writes 2 signed bytes:
#   steer, throttle   (each -100..100)   - same packet format as car.py/controller.py
# The motors are driven with the same mixing as car.py.
#
# Onboard LED colour:
#   forward = GREEN, reverse = RED, turning left = BLUE, turning right = WHITE

import bluetooth
import struct
import neopixel
import uasyncio as asyncio
from machine import Pin, PWM
from time import ticks_ms, ticks_diff

# =====================================================================
# SETTINGS - everything you may want to change is in this block
# =====================================================================

# ---------- BLE (must match aruco_follow.py) ----------
DEVICE_NAME = "ARUCO-BOT"
SERVICE_UUID = "6e0a0101-0000-4c0e-9c52-0d1c5a7a0001"
DRIVE_UUID = "6e0a0102-0000-4c0e-9c52-0d1c5a7a0001"    # laptop -> robot (write)
ADV_INTERVAL_US = 100000

# ---------- Motors ----------
# Motor 1 = LEFT (pins 14, 27), Motor 2 = RIGHT (pins 12, 13).
# PIN_A is the "forward" pin and PIN_B the "backward" pin of each motor.
LEFT_PIN_A = 12
LEFT_PIN_B = 13
RIGHT_PIN_A = 14
RIGHT_PIN_B = 27
LEFT_REVERSED = True        # set True if the LEFT motor spins the wrong way
RIGHT_REVERSED = False       # set True if the RIGHT motor spins the wrong way
PWM_FREQ_HZ = 1000
MAX_SPEED_PERCENT = 100      # cap on motor speed (1-100)

# ---------- Driving ----------
DRIVE_TIMEOUT_MS = 500       # stop if no drive packet arrives for this long (0 = disabled)
DRIVE_UPDATE_MS = 20         # how often the motors are updated

# ---------- Onboard LED ----------
# Assumed to be the onboard NeoPixel(s) on GPIO 15 (same as your controller board).
# Change LED_PIN / LED_COUNT if your board is different.
LED_PIN = 15
LED_COUNT = 4                # every pixel shows the same colour
LED_BRIGHTNESS = 0.2         # 0.0 - 1.0
LED_DEADBAND = 5             # |throttle| and |steer| below this = "not moving" -> LED off
COLOR_FORWARD = (0, 255, 0)      # green
COLOR_REVERSE = (255, 0, 0)      # red
COLOR_LEFT = (0, 0, 255)         # blue
COLOR_RIGHT = (255, 255, 255)    # white
COLOR_OFF = (0, 0, 0)

# =====================================================================

_IRQ_CENTRAL_CONNECT = 1
_IRQ_CENTRAL_DISCONNECT = 2
_IRQ_GATTS_WRITE = 3

_FLAG_WRITE_NO_RESPONSE = 0x0004
_FLAG_WRITE = 0x0008


# ---------------------------------------------------------------------
# LED
# ---------------------------------------------------------------------
pixels = neopixel.NeoPixel(Pin(LED_PIN), LED_COUNT)
_led_color = None


def set_led(color):
    """Show a colour on the onboard LED (only touches the pixels when it changes)."""
    global _led_color
    if color == _led_color:
        return
    _led_color = color
    scaled = tuple(int(c * LED_BRIGHTNESS) for c in color)
    for i in range(LED_COUNT):
        pixels[i] = scaled
    pixels.write()


def led_for(throttle, steer):
    """Pick the LED colour for a drive command.
    Mostly forward/back -> green/red, mostly turning -> blue (left) / white (right)."""
    if abs(throttle) < LED_DEADBAND and abs(steer) < LED_DEADBAND:
        return COLOR_OFF
    if abs(throttle) >= abs(steer):
        return COLOR_FORWARD if throttle > 0 else COLOR_REVERSE
    return COLOR_RIGHT if steer > 0 else COLOR_LEFT


# ---------------------------------------------------------------------
# Motors
# ---------------------------------------------------------------------
class Motor:
    def __init__(self, pin_fwd, pin_bwd, reversed_):
        if reversed_:
            pin_fwd, pin_bwd = pin_bwd, pin_fwd
        self.fwd = PWM(Pin(pin_fwd), freq=PWM_FREQ_HZ, duty_u16=0)
        self.bwd = PWM(Pin(pin_bwd), freq=PWM_FREQ_HZ, duty_u16=0)

    def set(self, speed):
        """speed: -100 (full backward) .. 0 (stop) .. 100 (full forward)"""
        speed = max(-100, min(100, int(speed)))
        duty = abs(speed) * 65535 // 100
        if speed > 0:
            self.bwd.duty_u16(0)
            self.fwd.duty_u16(duty)
        elif speed < 0:
            self.fwd.duty_u16(0)
            self.bwd.duty_u16(duty)
        else:
            self.fwd.duty_u16(0)
            self.bwd.duty_u16(0)


def mix(throttle, steer):
    """throttle, steer in -100..100 -> (left, right) speeds.
    steer > 0 turns right (left side faster / right side slower or backward),
    steer < 0 turns left. With throttle 0 the robot spins on the spot."""
    left = max(-100, min(100, throttle + steer))
    right = max(-100, min(100, throttle - steer))
    return left * MAX_SPEED_PERCENT // 100, right * MAX_SPEED_PERCENT // 100


# ---------------------------------------------------------------------
# BLE (peripheral)
# ---------------------------------------------------------------------
class RobotBLE:
    def __init__(self):
        self.ble = bluetooth.BLE()
        self.ble.active(True)
        self.ble.irq(self._irq)

        service = (
            bluetooth.UUID(SERVICE_UUID),
            ((bluetooth.UUID(DRIVE_UUID), _FLAG_WRITE | _FLAG_WRITE_NO_RESPONSE),),
        )
        ((self.h_drive,),) = self.ble.gatts_register_services((service,))

        self.conn = None
        self.steer = 0
        self.throttle = 0
        self.last_cmd = ticks_ms()
        self._advertise()

    @property
    def connected(self):
        return self.conn is not None

    def _advertise(self):
        name = DEVICE_NAME.encode()
        payload = b"\x02\x01\x06" + bytes((len(name) + 1, 0x09)) + name
        self.ble.gap_advertise(ADV_INTERVAL_US, adv_data=payload)
        print("Advertising as", DEVICE_NAME)

    def _irq(self, event, data):
        if event == _IRQ_CENTRAL_CONNECT:
            self.conn = data[0]
            self.steer = 0
            self.throttle = 0
            self.last_cmd = ticks_ms()
            print("Laptop connected")
        elif event == _IRQ_CENTRAL_DISCONNECT:
            self.conn = None
            self.steer = 0
            self.throttle = 0
            print("Laptop disconnected - motors stopped")
            self._advertise()
        elif event == _IRQ_GATTS_WRITE:
            handle = data[1]
            if handle == self.h_drive:
                raw = self.ble.gatts_read(handle)
                if len(raw) >= 2:
                    self.steer, self.throttle = struct.unpack("<bb", raw[:2])
                    self.last_cmd = ticks_ms()


# ---------------------------------------------------------------------
# Tasks
# ---------------------------------------------------------------------
async def drive_task(link, left, right):
    while True:
        timed_out = (DRIVE_TIMEOUT_MS > 0 and
                     ticks_diff(ticks_ms(), link.last_cmd) > DRIVE_TIMEOUT_MS)
        if not link.connected or timed_out:
            left.set(0)
            right.set(0)
            set_led(COLOR_OFF)
        else:
            thr, st = link.throttle, link.steer
            l, r = mix(thr, st)
            left.set(l)
            right.set(r)
            set_led(led_for(thr, st))
        await asyncio.sleep_ms(DRIVE_UPDATE_MS)


async def main():
    left = Motor(LEFT_PIN_A, LEFT_PIN_B, LEFT_REVERSED)
    right = Motor(RIGHT_PIN_A, RIGHT_PIN_B, RIGHT_REVERSED)
    set_led(COLOR_OFF)

    link = RobotBLE()
    asyncio.create_task(drive_task(link, left, right))
    while True:
        await asyncio.sleep(1)


try:
    asyncio.run(main())
finally:
    asyncio.new_event_loop()


