# chutes.py - ON THE ESP32 (autobot). Aim at the 3 drawing columns by TILTING the robot in
# place a fixed amount, measured with the WHEEL ENCODERS (no camera, no tags).
#
# How it is used in the mission:
#   laptop (mission_control.py): ONE_DRAW_SPOT = True and AIM_DEG = 0
#       -> parks ONCE, squared up, at the middle column ("DRAW 2") for every drawing marble
#   autobot (main.py, already there): before each drawing drop it calls go_to_chute(lane),
#       dispenses, then back_from_chute(lane) to turn back to square.
#
# Find TILT_COUNTS with tilt_cal_esp.py (same turn routine, so the number carries over).

import uasyncio as asyncio
from machine import Pin
from time import ticks_ms, ticks_diff

USE_IN_MISSION = True        # main.py tilts for DRAW 1 / DRAW 3 before dropping
RETURN_AFTER_DROP = True     # turn back to square after the drop

TILT_COUNTS = 380            # the REAL tilt for columns 1 / 3 (measured 2026-12-11: ~380 each way).
                             # turn() stops early by the coast below, so this is where it ENDS UP
CHUTES = {1: -1, 2: 0, 3: 1} # column -> direction: -1 = turn LEFT (counter-clockwise),
                             # +1 = turn RIGHT (clockwise), 0 = no tilt. Swap 1 and -1 if the
                             # robot tilts toward the wrong column.
TRIM_COUNTS = {1: 0, 2: 0, 3: 0}   # extra counts for one column only (signed, + = clockwise)
TURN_SPEED = 35              # % (lowest that still turns the robot reliably; same as calibration)
TURN_TIMEOUT_MS = 3000
SETTLE_MS = 300              # wait after stopping, so the count includes the coasting
COAST_COUNTS = 70            # how far it keeps turning after the motors stop (measured ~70).
                             # It keeps learning this, so it only needs to be roughly right.
MIN_TURN = 30                # turns smaller than this are skipped (a short turn still coasts
                             # ~70 counts, so "fixing" a 5-count error would make it worse)

LEFT_ENC = (26, 25)          # left wheel encoder A, B (Grove 3)
RIGHT_ENC = (39, 36)         # right wheel encoder A, B (Grove 7)
ENC_UNITS = (1, 2)           # hardware counters (unit 0 is the dispenser's)

_enc = None


def _pin(n):
    # GPIO 34-39 are input-only and have no internal pull-up
    return Pin(n, Pin.IN, Pin.PULL_UP) if n < 34 else Pin(n, Pin.IN)


def _encoders():
    global _enc
    if _enc is None:
        from machine import Encoder
        _enc = (Encoder(ENC_UNITS[0], _pin(LEFT_ENC[0]), _pin(LEFT_ENC[1]), phases=4),
                Encoder(ENC_UNITS[1], _pin(RIGHT_ENC[0]), _pin(RIGHT_ENC[1]), phases=4))
    return _enc


def lane_of(place):
    """"DRAW 3" -> 3, anything else -> None."""
    if place and place.startswith("DRAW"):
        try:
            return int(place.split()[-1])
        except ValueError:
            return None
    return None


def counts_for(lane):
    """Signed wheel counts for this column (+ = clockwise)."""
    return CHUTES.get(lane, 0) * TILT_COUNTS + TRIM_COUNTS.get(lane, 0)


def wheel_counts():
    le, re = _encoders()
    return le.value(), re.value()


last_wheels = (0, 0)         # counts each wheel moved in the last turn (for checking)


async def turn(signed_counts, set_wheels, speed=None):
    """Turn in place so that both wheels END UP having moved |signed_counts| on average
    (it cuts the motors COAST_COUNTS early and learns the coast as it goes).
    + = clockwise (left wheel forward, right wheel back). Returns the counts it really
    moved (signed), coasting included."""
    global COAST_COUNTS, last_wheels
    if abs(signed_counts) < MIN_TURN:
        return 0
    speed = TURN_SPEED if speed is None else speed
    le, re = _encoders()
    l0, r0 = le.value(), re.value()
    d = 1 if signed_counts > 0 else -1
    target = abs(signed_counts)
    cut = max(1, target - COAST_COUNTS)
    t0 = ticks_ms()
    set_wheels(d * speed, -d * speed)
    try:
        while (abs(le.value() - l0) + abs(re.value() - r0)) / 2 < cut:
            if ticks_diff(ticks_ms(), t0) > TURN_TIMEOUT_MS:
                print("chutes: turn TIMEOUT (wheels not moving? encoders not counting?)")
                break
            await asyncio.sleep_ms(1)
    finally:
        set_wheels(0, 0)
    await asyncio.sleep_ms(SETTLE_MS)
    dl, dr = le.value() - l0, re.value() - r0
    last_wheels = (dl, dr)
    moved = (abs(dl) + abs(dr)) / 2
    # learn the coast: if it ended past the target, cut earlier next time (and vice versa)
    coast = moved - cut
    if 0 <= coast < target:
        COAST_COUNTS = int(COAST_COUNTS + (coast - COAST_COUNTS) / 2)
    return d * int(moved)


_last = {}


async def go_to_chute(lane, set_wheels):
    c = counts_for(lane)
    _last[lane] = await turn(c, set_wheels)
    print("chutes: tilted for column %s: %+d counts (asked %+d)" % (lane, _last[lane], c))


async def back_from_chute(lane, set_wheels):
    moved = _last.pop(lane, 0)
    if moved:
        back = await turn(-moved, set_wheels)
        print("chutes: back to square: %+d counts" % back)
