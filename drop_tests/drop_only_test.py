# drop_only_test.py - AUTOBOT ESP32 (MicroPython). Tests ONLY the marble dispenser
# (DC motor + encoder). No wheels, no turning, no camera, no other files needed.
#
# Run it on its own (Thonny "Run" or `mpremote run drop_only_test.py`), after stopping main.py.
#   Enter   = one drop (push out to the next position; fixes it if it went too far)
#   o / i   = nudge out / in (to line it up by hand; drops then count from there)
#   e       = print the encoder count
#   t 400   = (timed mode) change OUT_MS to 400 for this session
#   b 400   = (timed mode) change IN_MS (back) to 400 for this session
#   c 656   = (encoder mode) change COUNTS (how far one drop pushes) for this session
#   s 30    = change SPEED (%) for this session (slower = less overshoot)
#   r       = toggle RETURN_BACK (pull back after each drop, or not)
#   z       = set the encoder count to 0 (then turn by hand one marble's worth, press e)
#   q       = quit
#
# Encoder A and B are swapped (A on 25, B on 26) so pushing OUT counts UP (positive).
#
# Too far: drop n always aims at n * COUNTS counted from the last "z" (or "c", "o", "i").
# The motor stops a little early (it learns how far it coasts), brakes, and if it still
# ended more than TOLERANCE past the target it backs up slowly to it. So a miss on one drop
# never adds up over the next ones.
#
# USE_ENCODER = False runs the motor for OUT_MS out and IN_MS back instead of counting
# encoder ticks, so you can test the motor with the encoder unplugged or not working.

import time
from machine import Pin, PWM

# ===================== SETTINGS (Brian's wiring, 2026-12-07) =====================
M1, M2 = 18, 19          # dispenser motor: L298N inputs on GPIO 18/19
ENC_A, ENC_B = 32, 33    # encoder (swap if OUT counts down)
FREQ_HZ = 50             # same as dc_motor.py
SPEED = 50               # percent
OUT_DIRECTION = 0        # 1 = pushes OUT with the L298N wiring (Brian, 2026-12-07)
COUNTS = 610             # encoder counts for one marble (Brian measured 610)
PAUSE_MS = 500           # wait at the end so the marble rolls off
TIMEOUT_MS = 4000        # stop if it hasn't got there (jam / wrong pins / encoder not counting)
NUDGE = 300              # counts for the o / i commands
USE_ENCODER = True       # False = timed: run OUT_MS out, PAUSE_MS, IN_MS back
OUT_MS = 500             # timed mode: how long to push out
IN_MS = 500              # timed mode: how long to pull back
NUDGE_MS = 100           # timed mode: o / i run this long
RETURN_BACK = False      # False = only push OUT for each drop (no pulling back afterwards)
BRAKE_MS = 150           # after stopping, both motor pins high this long = brake (less coasting)
AUTO_LEAD = True         # learn how far it coasts and stop that much early next time
TOLERANCE = 60           # counts past the target that are OK; more than this = back up
START_LEAD = 400         # first guess of the coast (Brian's L298N run: ~400), so drop 1 is close too
FIX_SPEED = 70           # percent, speed for backing up (30% is too weak on the L298N at 6.5 V)
ENC_PULL_UP = True       # internal pull-ups on the encoder pins (stops floating pins counting noise)
# ===========================================================================================


class Count(object):     # from your dc_motor.py
    def __init__(self, A, B):
        pull = Pin.PULL_UP if ENC_PULL_UP else None
        self.A = Pin(A, Pin.IN, pull)
        self.B = Pin(B, Pin.IN, pull)
        self.counter = 0
        self.A.irq(self.cb, Pin.IRQ_FALLING | Pin.IRQ_RISING)
        self.B.irq(self.cb, Pin.IRQ_FALLING | Pin.IRQ_RISING)

    def cb(self, msg):
        other, inc = (self.B, 1) if msg == self.A else (self.A, -1)
        self.counter += -inc if msg.value() != other.value() else inc



enc = Count(ENC_A, ENC_B) if USE_ENCODER else None
p1 = PWM(Pin(M1), freq=FREQ_HZ, duty_u16=0)
p2 = PWM(Pin(M2), freq=FREQ_HZ, duty_u16=0)

origin = 0               # encoder value where drop counting starts
step = 0                 # drops since origin
lead = START_LEAD        # counts to stop early (learned)


def stop():
    p1.duty_u16(0)
    p2.duty_u16(0)


def brake():
    """Both motor pins high = brake on the Robo ESP32's driver (both low = coast)."""
    if BRAKE_MS > 0:
        p1.duty_u16(65535)
        p2.duty_u16(65535)
        time.sleep_ms(BRAKE_MS)
    stop()


def start(direction, speed=None):
    duty = int((SPEED if speed is None else speed) * 65535 / 100)
    if direction:
        p1.duty_u16(duty)
        p2.duty_u16(0)
    else:
        p1.duty_u16(0)
        p2.duty_u16(duty)


def run_until(direction, done, speed=None):
    t0 = time.ticks_ms()
    start(direction, speed)
    try:
        while not done():
            if time.ticks_diff(time.ticks_ms(), t0) > TIMEOUT_MS:
                print("  TIMEOUT at", enc.counter, "- jammed, wrong pins, or encoder not counting")
                return False
            time.sleep_ms(2)
        return True
    finally:
        stop()


def restart_here():
    global origin, step, lead
    origin = enc.counter if enc else 0
    step = 0
    lead = START_LEAD        # new start / new COUNTS: start from the usual coast


def pos():
    """How far out from origin (positive = out)."""
    return enc.counter - origin


def move(counts):
    """counts > 0 = out, < 0 = in."""
    if not USE_ENCODER:
        run_for(OUT_DIRECTION if counts > 0 else 1 - OUT_DIRECTION, NUDGE_MS)
        print("  nudged", "out" if counts > 0 else "in", NUDGE_MS, "ms")
        return
    s = enc.counter
    d = OUT_DIRECTION if counts > 0 else 1 - OUT_DIRECTION
    run_until(d, lambda: abs(enc.counter - s) >= abs(counts))
    brake()
    print("  moved", enc.counter - s, "-> encoder", enc.counter, "(drops count from here)")
    restart_here()


def run_for(direction, ms):
    start(direction)
    try:
        time.sleep_ms(ms)
    finally:
        stop()


def drop_timed():
    print("  out", OUT_MS, "ms")
    run_for(OUT_DIRECTION, OUT_MS)
    if RETURN_BACK:
        time.sleep_ms(PAUSE_MS)
        print("  back", IN_MS, "ms")
        run_for(1 - OUT_DIRECTION, IN_MS)


def drop():
    global step, lead
    if not USE_ENCODER:
        return drop_timed()
    step += 1
    goal = step * COUNTS
    if pos() >= goal:
        print("  already at", pos(), "- past drop", step, "goal", goal, "(skipped)")
        return
    t0 = time.ticks_ms()
    ok = run_until(OUT_DIRECTION, lambda: pos() >= goal - lead)
    stopped = pos()
    brake()
    time.sleep_ms(100)
    coasted_to = pos()
    if not ok and stopped < 0:
        print("  counting DOWN while pushing out: swap ENC_A and ENC_B back")
    fixed = ""
    if ok and coasted_to > goal + TOLERANCE:               # went too far: back up slowly
        back_lead = (coasted_to - goal) // 3          # it coasts backwards too: stop a bit early
        run_until(1 - OUT_DIRECTION, lambda: pos() <= goal + back_lead, speed=FIX_SPEED)
        brake()
        fixed = " | backed up to %d" % pos()
    if AUTO_LEAD and ok:
        lead = max(0, min(COUNTS - 50, lead + (coasted_to - goal) // 2))   # half-steps: steadier
    time.sleep_ms(PAUSE_MS)
    print("  drop %d: goal %d | stopped %d | coasted to %d (%+d)%s | %d ms | next stop-early %d"
          % (step, goal, stopped, coasted_to, coasted_to - goal, fixed,
             time.ticks_diff(time.ticks_ms(), t0), lead))
    if not RETURN_BACK:
        return
    s = enc.counter
    run_until(1 - OUT_DIRECTION, lambda: pos() <= 0)
    brake()
    restart_here()
    print("  pulled back to", enc.counter, "(was", s, ")")


stop()
print("Dispenser test (%s). Enter = drop, o/i = nudge, e = encoder, z = zero, c N = counts, q = quit"
      % ("encoder" if USE_ENCODER else "timed, no encoder"))
n = 0
try:
    while True:
        a = input("drop %d> " % (n + 1)).strip().lower()
        if a == "q":
            break
        elif a == "o":
            move(NUDGE)
        elif a == "i":
            move(-NUDGE)
        elif a == "e":
            print("  encoder", enc.counter if enc else "off (USE_ENCODER = False)")
        elif a.startswith("t "):
            OUT_MS = int(a.split()[1])
            print("  OUT_MS =", OUT_MS, "(IN_MS =", IN_MS, ")")
        elif a.startswith("c "):
            COUNTS = abs(int(a.split()[1]))     # the sign doesn't matter: direction is OUT_DIRECTION
            if enc:
                restart_here()
            print("  COUNTS =", COUNTS, "(drops count from here)")
        elif a.startswith("s "):
            SPEED = int(a.split()[1])
            print("  SPEED =", SPEED)
        elif a == "r":
            RETURN_BACK = not RETURN_BACK
            print("  RETURN_BACK =", RETURN_BACK)
        elif a == "z":
            if enc:
                enc.counter = 0
                restart_here()
            print("  encoder = 0")
        elif a.startswith("b "):
            IN_MS = int(a.split()[1])
            print("  IN_MS =", IN_MS)
        elif a == "":
            drop()
            n += 1
        else:
            print("  Enter, o, i, e, r, z, c COUNTS, s SPEED, t MS, b MS or q")
finally:
    stop()
    print("stopped,", n, "drops")
