# marble_eye.py
# ESP32 (MicroPython) side of the OpenMV camera, over I2C. Copy this file to the ESP32.
# The camera (openmv_marble_color.py) is an I2C target at address 0x12 and keeps a
# block of registers up to date; this file reads them and writes commands.
#
# Use from other code:
#     from marble_eye import MarbleEye
#     eye = MarbleEye()
#     color, votes = eye.read_color()      # e.g. ("red", 8), ("empty", 9), or (None, 0) if no answer
#     s = eye.read()                       # everything at once (dict), or None: see read()
#     eye.go() / eye.stop()                # let the camera drive the robot, or not
#     eye.train()                          # full guided training on the camera (about a minute)
#     eye.train("red")                     # learn the marble in the box now as "red"
#
# robot_i2c.py uses this file for driving. Test on its own: run this file
# (Thonny "Run" or `mpremote run marble_eye.py`). It prints a reading every second.

import time
from machine import I2C, Pin
from time import ticks_ms, ticks_diff

# =====================================================================
# SETTINGS - everything you may want to change is in this block
# =====================================================================
I2C_ID = 0               # ESP32 hardware I2C 0
SCL_PIN = 22             # ESP32 SCL -> OpenMV P4  (free on the car: motors 12/13/14/27, LEDs 15)
SDA_PIN = 21             # ESP32 SDA -> OpenMV P5
FREQ = 100000            # 100 kHz: slow and safe over hookup wires
CAM_ADDR = 0x12          # must match I2C_ADDR in the camera script
# =====================================================================

# Register map (same as the top of openmv_marble_color.py)
R_MAGIC, R_SEQ, R_STEER, R_THROTTLE, R_STATE = 0, 1, 2, 3, 4
R_COLOR, R_VOTES, R_L, R_A, R_B, R_DIST = 5, 6, 7, 8, 9, 10
R_BUSY, R_RESULT, R_TAGS = 11, 12, 13
R_CMD, R_CMD_ARG = 16, 17
CMD_GO, CMD_STOP, CMD_TRAIN_ALL, CMD_TRAIN_ONE = 1, 2, 3, 4
N_READ = 14              # registers 0..13 are read in one go

STATES = ("idle", "turn", "forward", "reverse", "align", "done", "lost", "search", "paused")
COLOR_CODES = ("unknown", "empty", "red", "green", "blue", "black", "white")   # same as the camera script


def _s8(b):
    """Byte -> signed -128..127."""
    return b - 256 if b > 127 else b


class MarbleEye:
    def __init__(self, i2c=None):
        self.i2c = i2c or I2C(I2C_ID, scl=Pin(SCL_PIN), sda=Pin(SDA_PIN), freq=FREQ)

    def read(self):
        """All camera registers as a dict, or None if the camera did not answer
        (or the first byte is not 0xA5, which means wrong wiring/address)."""
        try:
            r = self.i2c.readfrom_mem(CAM_ADDR, 0, N_READ)
        except OSError:
            return None
        if r[R_MAGIC] != 0xA5:
            return None
        return {
            "seq": r[R_SEQ],
            "steer": _s8(r[R_STEER]),
            "throttle": _s8(r[R_THROTTLE]),
            "state": STATES[r[R_STATE]] if r[R_STATE] < len(STATES) else "idle",
            "color": COLOR_CODES[r[R_COLOR]] if r[R_COLOR] < len(COLOR_CODES) else "unknown",
            "votes": r[R_VOTES],
            "lab": (r[R_L], _s8(r[R_A]), _s8(r[R_B])),
            "dist": r[R_DIST],
            "busy": r[R_BUSY] == 1,
            "result": r[R_RESULT],
            "tags": r[R_TAGS],
        }

    def ping(self):
        """True if the camera is alive and wired correctly."""
        return self.read() is not None

    def scan(self):
        """Addresses on the bus (handy for checking wiring: 0x12 = 18 should be there)."""
        return self.i2c.scan()

    def read_color(self):
        """(color, votes). color is e.g. 'red', 'empty', 'unknown', or None if no reply."""
        s = self.read()
        if s is None:
            return None, 0
        return s["color"], s["votes"]

    def read_lab(self):
        """(L, A, B) in the camera's box, or None."""
        s = self.read()
        return None if s is None else s["lab"]

    def command(self, cmd, arg=0, wait_ms=0):
        """Write a command. With wait_ms, wait until the camera has done it.
        Returns True (done OK), False (error / timeout), or None (not waited)."""
        try:
            self.i2c.writeto_mem(CAM_ADDR, R_RESULT, bytes([0]))     # clear old result
            self.i2c.writeto_mem(CAM_ADDR, R_CMD_ARG, bytes([arg]))  # argument first ...
            self.i2c.writeto_mem(CAM_ADDR, R_CMD, bytes([cmd]))      # ... then the command
        except OSError as e:
            print("I2C write failed:", e)
            return False
        if not wait_ms:
            return None
        start = ticks_ms()
        while ticks_diff(ticks_ms(), start) < wait_ms:
            time.sleep_ms(50)
            try:
                r = self.i2c.readfrom_mem(CAM_ADDR, R_RESULT, 1)[0]
            except OSError:
                continue                 # camera busy (training): keep waiting
            if r:
                return r == 1
        return False

    def go(self):
        return self.command(CMD_GO, wait_ms=500)

    def stop(self):
        return self.command(CMD_STOP, wait_ms=500)

    def train(self, name=None):
        """train("red"): learn the marble in the box now as red (a few seconds).
        train():      full guided training on the camera (about a minute; watch its LED)."""
        if name:
            if name not in COLOR_CODES[1:]:
                print("Can only train:", COLOR_CODES[1:])
                return False
            return self.command(CMD_TRAIN_ONE, COLOR_CODES.index(name), wait_ms=10000)
        return self.command(CMD_TRAIN_ALL, wait_ms=180000)

    def wait_for_color(self, timeout_ms=2000):
        """Keep asking until the camera reports a real color (not empty/unknown) or time runs out."""
        start = ticks_ms()
        while ticks_diff(ticks_ms(), start) < timeout_ms:
            color, votes = self.read_color()
            if color not in (None, "empty", "unknown"):
                return color
            time.sleep_ms(100)
        return None


def test():
    eye = MarbleEye()
    print("I2C scan:", [hex(a) for a in eye.scan()], "(camera should be 0x12)")
    while not eye.ping():
        print("  no answer - check SCL/SDA, GND, pull-ups, and that the cam script is running")
        time.sleep(1)
    print("Camera OK")
    while True:
        print(eye.read())
        time.sleep(1)


if __name__ == "__main__":
    test()
