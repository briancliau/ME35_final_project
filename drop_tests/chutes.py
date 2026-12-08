# chutes.py - AUTOBOT ESP32 (MicroPython).
# THE one place to tune how the autobot lines its dispenser up with each drawing-corner chute.
#
# Idea: the chutes are only ~3 cm apart, which is too fine for the overhead camera. So the
# laptop parks the robot ONCE in front of the drawing corner, and the robot itself turns a
# little to aim the dispenser at chute 1, 2 or 3, drops, and turns back.
#
#   Before a drop into lane N:  turn CHUTES[N][0] ms, then drive CHUTES[N][1] ms
#   After the drop (if RETURN_AFTER_DROP): the same moves backwards, in reverse order
#
# turn_ms  > 0 = turn RIGHT (clockwise seen from above), < 0 = LEFT, 0 = no turn
# drive_ms > 0 = nudge FORWARD,                           < 0 = BACK, 0 = no nudge
#
# Tune it with drop_test.py (commands "set", "speed", "mode", ..., then "save").
# "save" rewrites ONLY the block between the two VALUES lines below, so you can also just
# edit the numbers here by hand. Everything outside that block is kept.
#
# The real mission only uses this when USE_IN_MISSION = True. Then set DRAW 1, DRAW 2 and
# DRAW 3 in the laptop's PLACES (mission_control.py) to the SAME parking spot (with
# ONE_DRAW_SPOT = True there), because the turning here replaces the laptop's lane offsets.

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio

# ----- VALUES START (drop_test.py "save" rewrites this block) -----
TURN_SPEED = 35  # % wheel speed while turning (lower = finer, too low = wheels stall)
DRIVE_SPEED = 35  # % wheel speed for the forward/back nudge
TURN_MODE = 'spin'  # 'spin' = wheels opposite (turns in place), 'pivot' = only one wheel moves
SETTLE_MS = 300  # wait after each move so the robot stops wobbling
RETURN_AFTER_DROP = True  # undo the moves after each drop (back to the parked heading)
USE_IN_MISSION = False  # True = main.py turns to the chute on every "DRAW n" drop
CHUTES = {  # lane: (turn_ms, drive_ms)
    1: (-120, 0),
    2: (0, 0),
    3: (120, 0),
}
# ----- VALUES END -----

_KEYS = ("TURN_SPEED", "DRIVE_SPEED", "TURN_MODE", "SETTLE_MS", "RETURN_AFTER_DROP", "USE_IN_MISSION")
_NOTES = {
    "TURN_SPEED": "% wheel speed while turning (lower = finer, too low = wheels stall)",
    "DRIVE_SPEED": "% wheel speed for the forward/back nudge",
    "TURN_MODE": "'spin' = wheels opposite (turns in place), 'pivot' = only one wheel moves",
    "SETTLE_MS": "wait after each move so the robot stops wobbling",
    "RETURN_AFTER_DROP": "undo the moves after each drop (back to the parked heading)",
    "USE_IN_MISSION": "True = main.py turns to the chute on every \"DRAW n\" drop",
}
_START = "# ----- VALUES START"
_END = "# ----- VALUES END"
FILE = "chutes.py"


def lane_of(place):
    """'DRAW 2' -> 2, anything else -> None."""
    if place and place.startswith("DRAW"):
        try:
            n = int(place.split()[1])
            return n if n in CHUTES else None
        except (IndexError, ValueError):
            return None
    return None


def _turn_wheels(turn_ms):
    if TURN_MODE == "pivot":            # the outside wheel goes forward, the other stays
        return (TURN_SPEED, 0) if turn_ms > 0 else (0, TURN_SPEED)
    s = TURN_SPEED if turn_ms > 0 else -TURN_SPEED
    return (s, -s)


def _drive_wheels(drive_ms):
    s = DRIVE_SPEED if drive_ms > 0 else -DRIVE_SPEED
    return (s, s)


async def _pulse(set_wheels, wheels, ms):
    if ms <= 0:
        return
    set_wheels(wheels[0], wheels[1])
    try:
        await asyncio.sleep_ms(ms)
    finally:
        set_wheels(0, 0)
    await asyncio.sleep_ms(SETTLE_MS)


async def turn(set_wheels, turn_ms, undo=False):
    """Turn for |turn_ms|. undo=True plays the same turn exactly backwards."""
    if not turn_ms:
        return
    l, r = _turn_wheels(turn_ms)
    if undo:
        l, r = -l, -r
    await _pulse(set_wheels, (l, r), abs(turn_ms))


async def drive(set_wheels, drive_ms, undo=False):
    if not drive_ms:
        return
    l, r = _drive_wheels(drive_ms)
    if undo:
        l, r = -l, -r
    await _pulse(set_wheels, (l, r), abs(drive_ms))


async def go_to_chute(lane, set_wheels):
    """From the parked heading, aim the dispenser at chute `lane`."""
    turn_ms, drive_ms = CHUTES[lane]
    await turn(set_wheels, turn_ms)
    await drive(set_wheels, drive_ms)


async def back_from_chute(lane, set_wheels):
    """Undo go_to_chute(lane): nudge back first, then turn back."""
    turn_ms, drive_ms = CHUTES[lane]
    await drive(set_wheels, drive_ms, undo=True)
    await turn(set_wheels, turn_ms, undo=True)


def values_text():
    lines = []
    g = globals()
    for k in _KEYS:
        lines.append("%s = %r  # %s" % (k, g[k], _NOTES[k]))
    lines.append("CHUTES = {  # lane: (turn_ms, drive_ms)")
    for lane in sorted(CHUTES):
        t, d = CHUTES[lane]
        lines.append("    %d: (%d, %d)," % (lane, t, d))
    lines.append("}")
    return "\n".join(lines)


def show():
    print(values_text())


def save(path=FILE):
    """Write the current values into chutes.py on the board (only the VALUES block)."""
    import os
    with open(path) as f:
        text = f.read()
    a = text.find(_START)
    b = text.find(_END)
    if a < 0 or b < 0:
        raise ValueError("chutes.py lost its VALUES START / VALUES END lines")
    a = text.find("\n", a) + 1
    new = text[:a] + values_text() + "\n" + text[b:]
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        f.write(new)
    try:
        os.remove(path)
    except OSError:
        pass
    os.rename(tmp, path)
    print("saved to", path)
