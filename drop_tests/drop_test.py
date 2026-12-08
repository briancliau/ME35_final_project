# drop_test.py - AUTOBOT ESP32 (MicroPython). Hands-on test of the marble drops at the
# drawing corner, WITHOUT the laptop, Bluetooth or MQTT.
#
# Copy to the board next to chutes.py and dispenser.py (marble_eye.py optional, for the
# color check). Stop main.py first (Ctrl-C in Thonny), then run this file (Thonny "Run"
# or `mpremote run drop_test.py`) and type commands. "help" lists them.
#
# Typical session
#   1. Park the robot by hand where the laptop parks it for "DRAW 2" (straight at chute 2).
#   2. drop              does the dispenser push one marble out and come back?
#   3. aim 1             turns to chute 1 and stays there: is the dispenser over chute 1?
#      adj 1 20          turn 20 ms more to the right for chute 1 (-20 = more left), re-aims
#      ...repeat for chutes 2 and 3...
#   4. c 1 / c 2 / c 3   the full thing for one marble: turn, drop, turn back
#   5. col 1             one whole picture column: 3 marbles into chute 1
#   6. draw rgb k.b g.r  the whole 3x3 picture, column by column, like the mission
#   7. save              writes the numbers into chutes.py (main.py uses that file)
#
# All the turning numbers live in chutes.py. The pins below must match main.py.

import time
try:
    import uasyncio as asyncio
except ImportError:
    import asyncio
from machine import Pin, PWM

import chutes
from dispenser import Dispenser

# =====================================================================
# PINS - copy from main.py if you change them there
# =====================================================================
LEFT_PIN_A, LEFT_PIN_B = 14, 27
RIGHT_PIN_A, RIGHT_PIN_B = 12, 13
LEFT_REVERSED = False
RIGHT_REVERSED = False
PWM_FREQ_HZ = 1000

DISP_M1, DISP_M2 = 25, 26
DISP_ENC_A, DISP_ENC_B = 34, 35
DISP_FREQ_HZ = 50
DISP_SPEED = 50
DISP_OUT_DIRECTION = 0
DISP_COUNTS = 6000
DISP_PAUSE_MS = 500
DISP_TIMEOUT_MS = 4000

CHECK_COLOR = False       # in "col"/"draw": read the marble with the OpenMV cam before dropping
MIN_VOTES = 6
# =====================================================================

CODE = {"r": "red", "g": "green", "b": "blue", "k": "black"}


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


left_motor = Motor(LEFT_PIN_A, LEFT_PIN_B, LEFT_REVERSED)
right_motor = Motor(RIGHT_PIN_A, RIGHT_PIN_B, RIGHT_REVERSED)


def set_wheels(left, right):
    left_motor.set(left)
    right_motor.set(right)


set_wheels(0, 0)
dispenser = Dispenser(DISP_M1, DISP_M2, DISP_ENC_A, DISP_ENC_B, freq=DISP_FREQ_HZ,
                      speed=DISP_SPEED, out_direction=DISP_OUT_DIRECTION, counts=DISP_COUNTS,
                      pause_ms=DISP_PAUSE_MS, timeout_ms=DISP_TIMEOUT_MS)

eye = None
if CHECK_COLOR:
    try:
        from marble_eye import MarbleEye
        eye = MarbleEye()
        if not eye.ping():
            print("(camera not answering on I2C: drops without a color check)")
            eye = None
    except Exception as e:
        print("(no camera:", e, "- drops without a color check)")
        eye = None

aimed = None             # chute the robot is turned to right now (after "aim")


def run(coro):
    try:
        asyncio.run(coro)
    finally:
        set_wheels(0, 0)
        dispenser.stop()
        asyncio.new_event_loop()


# ---------------------------------------------------------------------
# Moves
# ---------------------------------------------------------------------
async def _aim(lane):
    global aimed
    if aimed == lane:
        return
    if aimed is not None:
        await chutes.back_from_chute(aimed, set_wheels)
        aimed = None
    print("aim chute", lane, "turn_ms, drive_ms =", chutes.CHUTES[lane])
    await chutes.go_to_chute(lane, set_wheels)
    aimed = lane


async def _back():
    global aimed
    if aimed is not None:
        print("back from chute", aimed)
        await chutes.back_from_chute(aimed, set_wheels)
        aimed = None


async def _chute_drop(lane):
    """Exactly what main.py does for "DRAW lane": aim, drop, turn back."""
    await _aim(lane)
    await dispenser.drop()
    if chutes.RETURN_AFTER_DROP:
        await _back()


def read_color():
    if eye is None:
        return None
    name, votes = eye.read_color()
    return name if votes >= MIN_VOTES else None


def ask(prompt):
    """Enter = go, s = skip, q = stop."""
    a = input(prompt + "  [Enter = drop, s = skip, q = stop] ").strip().lower()
    return "q" if a.startswith("q") else ("s" if a.startswith("s") else "go")


def drop_sequence(cells):
    """cells = 9 letters in drop order (lane 1 slots 1-3, lane 2 ..., '.' = empty)."""
    n = 0
    for i, c in enumerate(cells):
        if c not in CODE:
            continue
        lane, slot = i // 3 + 1, i % 3 + 1
        while True:
            a = ask("Load %s for lane %d slot %d." % (CODE[c].upper(), lane, slot))
            if a != "go":
                break
            seen = read_color()
            if eye is not None and seen != CODE[c]:
                print("camera sees", seen, "- not", CODE[c] + ". Load the right marble (or s to skip).")
                continue
            break
        if a == "q":
            print("stopped")
            break
        if a == "s":
            continue
        run(_chute_drop(lane))
        n += 1
    run(_back())
    print("done:", n, "marbles dropped")


def picture_to_order(rows):
    """3 picture rows (top first) -> 9 letters in drop order, column by column."""
    out = ""
    for col in range(3):
        for row in range(3):
            out += rows[row][col]
    return out


# ---------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------
HELP = """
 TURNING (numbers live in chutes.py; turn_ms > 0 = right, < 0 = left)
  show                     current chute settings
  aim N                    turn to chute N and STAY there (look if it lines up)
  back                     turn back to the parked heading
  set N TURN [DRIVE]       chute N: turn_ms (and drive_ms nudge, > 0 = forward)
  adj N MS                 add MS to chute N's turn_ms (e.g. adj 1 -15), then re-aim
  nudge N MS               add MS to chute N's drive_ms, then re-aim
  speed TURN [DRIVE]       TURN_SPEED (and DRIVE_SPEED) in %
  mode spin|pivot          spin in place, or pivot on one wheel
  settle MS                pause after each move
  return on|off            turn back after each drop
  mission on|off           USE_IN_MISSION: main.py turns to chutes for real
  save                     write all of the above into chutes.py
 RAW MOVES (to explore; not saved)
  l MS / r MS              turn left / right MS at TURN_SPEED
  f MS / b MS              drive forward / back MS at DRIVE_SPEED
 DROPPING
  drop                     dispenser only, no turning
  c N                      chute N: aim, drop, turn back (what the mission does)
  col N                    3 marbles into chute N (one picture column)
  draw [ROW ROW ROW]       whole 3x3 picture, column by column. Rows top first,
                           e.g. draw rgb k.b g.r  (. = empty). No rows = 9 marbles.
  draw ORDER               9 letters already in drop order (the laptop's L list)
  out N / in N             move the dispenser N encoder counts
  enc                      dispenser encoder position
  counts N                 dispenser push-out counts (this session only; main.py DISP_COUNTS)
  cam                      what the camera sees
  q                        quit
"""


def lane_arg(parts, i=1):
    n = int(parts[i])
    if n not in chutes.CHUTES:
        raise ValueError("chute must be one of %s" % sorted(chutes.CHUTES))
    return n


def on_off(word):
    return word.lower() in ("on", "1", "true", "yes", "y")


def command(line):
    p = line.split()
    if not p:
        return True
    cmd = p[0].lower()
    if cmd in ("q", "quit", "exit"):
        run(_back())
        return False
    elif cmd in ("help", "h", "?"):
        print(HELP)
    elif cmd == "show":
        chutes.show()
        print("aimed at:", aimed, "| encoder:", dispenser.pos(), "| counts:", dispenser.counts)
    elif cmd == "aim":
        run(_aim(lane_arg(p)))
    elif cmd == "back":
        run(_back())
    elif cmd == "set":
        n = lane_arg(p)
        t = int(p[2])
        d = int(p[3]) if len(p) > 3 else chutes.CHUTES[n][1]
        run(_back())                                   # undo with the OLD numbers first
        chutes.CHUTES[n] = (t, d)
        print("chute", n, "=", chutes.CHUTES[n], "(not saved yet)")
    elif cmd in ("adj", "nudge"):
        n = lane_arg(p)
        ms = int(p[2])
        run(_back())                                   # undo with the OLD numbers first
        t, d = chutes.CHUTES[n]
        chutes.CHUTES[n] = (t + ms, d) if cmd == "adj" else (t, d + ms)
        print("chute", n, "=", chutes.CHUTES[n], "(not saved yet)")
        run(_aim(n))
    elif cmd == "speed":
        run(_back())
        chutes.TURN_SPEED = int(p[1])
        if len(p) > 2:
            chutes.DRIVE_SPEED = int(p[2])
        print("TURN_SPEED", chutes.TURN_SPEED, "DRIVE_SPEED", chutes.DRIVE_SPEED)
    elif cmd == "mode":
        if p[1] not in ("spin", "pivot"):
            raise ValueError("mode spin or mode pivot")
        run(_back())
        chutes.TURN_MODE = p[1]
        print("TURN_MODE", chutes.TURN_MODE)
    elif cmd == "settle":
        chutes.SETTLE_MS = int(p[1])
    elif cmd == "return":
        chutes.RETURN_AFTER_DROP = on_off(p[1])
        print("RETURN_AFTER_DROP", chutes.RETURN_AFTER_DROP)
    elif cmd == "mission":
        chutes.USE_IN_MISSION = on_off(p[1])
        print("USE_IN_MISSION", chutes.USE_IN_MISSION,
              "(also set ONE_DRAW_SPOT on the laptop)" if chutes.USE_IN_MISSION else "")
    elif cmd == "save":
        chutes.save()
    elif cmd in ("l", "r"):
        ms = int(p[1])
        run(chutes.turn(set_wheels, ms if cmd == "r" else -ms))
    elif cmd in ("f", "b"):
        ms = int(p[1])
        run(chutes.drive(set_wheels, ms if cmd == "f" else -ms))
    elif cmd == "drop":
        run(dispenser.drop())
    elif cmd == "c":
        run(_chute_drop(lane_arg(p)))
    elif cmd == "col":
        n = lane_arg(p)
        cells = "." * 9
        cells = cells[:(n - 1) * 3] + "rrr" + cells[n * 3:]
        if eye is not None and len(p) > 2:             # col 1 rgb = check those colors
            cells = cells[:(n - 1) * 3] + p[2][:3] + cells[n * 3:]
        elif eye is not None:
            print("(no colors given: color check off for this column)")
        _with_check(cells, check=eye is not None and len(p) > 2)
    elif cmd == "draw":
        if len(p) == 4:
            rows = [w[:3] for w in p[1:4]]
            if any(len(r) != 3 for r in rows):
                raise ValueError("give 3 rows of 3 letters, e.g. draw rgb k.b g.r")
            cells = picture_to_order(rows)
        elif len(p) == 2 and len(p[1]) == 9:
            cells = p[1]
        elif len(p) == 1:
            cells = "rrrrrrrrr"
        else:
            raise ValueError("draw rgb k.b g.r   or   draw <9 letters in drop order>")
        cells = cells.lower()
        order = ["(%d,%d)%s" % (i // 3 + 1, i % 3 + 1, c) for i, c in enumerate(cells) if c in CODE]
        print("drop order (lane,slot):", " ".join(order))
        _with_check(cells, check=len(p) > 1)
    elif cmd in ("out", "in"):
        n = abs(int(p[1]))
        run(dispenser.jog(n if cmd == "out" else -n))
    elif cmd == "enc":
        print("encoder:", dispenser.pos())
    elif cmd == "counts":
        dispenser.counts = int(p[1])
        print("dispenser counts", dispenser.counts, "(set DISP_COUNTS in main.py to keep it)")
    elif cmd == "cam":
        if eye is None:
            print("no camera")
        else:
            print(eye.read())
    else:
        print("unknown command, type help")
    return True


def _with_check(cells, check):
    """Run a drop sequence; skip the color check when the colors are just placeholders."""
    global eye
    saved = eye
    if not check:
        eye = None
    try:
        drop_sequence(cells)
    finally:
        eye = saved


def main():
    print("drop_test: type help. Park the robot facing chute 2 first.")
    chutes.show()
    while True:
        try:
            line = input("drop> ")
        except (EOFError, KeyboardInterrupt):
            break
        try:
            if not command(line):
                break
        except KeyboardInterrupt:
            print("stopped")
        except Exception as e:
            print("error:", e)
        finally:
            set_wheels(0, 0)
            dispenser.stop()
    set_wheels(0, 0)
    dispenser.stop()
    print("bye (unsaved changes are lost; type save before q to keep them)")


main()
