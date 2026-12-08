# drop_auto_test.py - AUTOBOT ESP32 (MicroPython). Runs the marble dispenser N_DROPS times
# by itself: no typing, no calibration. Same drop as drop_only_test.py (encoder, brake,
# stop-early, back up if it went too far, positions counted from where it starts).
#
# Run it (Thonny "Run" or `mpremote run drop_auto_test.py`) after stopping main.py.
# Ctrl-C stops it at any time (the motor is switched off).

import time
from machine import Pin, PWM

# ===================== SETTINGS (Brian's wiring, 2026-12-07) =====================
N_DROPS = 10             # how many drops
BETWEEN_MS = 1500        # wait between drops
M1, M2 = 14, 27          # dispenser motor: board motor terminal M2 (GPIO 14/27)
ENC_A, ENC_B = 25, 26    # swapped so OUT counts up (wires: encoder A on 26, B on 25)
FREQ_HZ = 50
SPEED = 50               # percent
OUT_DIRECTION = 0        # 0 = pushes OUT, 1 = the other way
COUNTS = 250             # encoder counts for one marble
TIMEOUT_MS = 4000        # stop if it hasn't got there (jam / wrong pins / encoder not counting)
BRAKE_MS = 150           # both motor pins high this long after stopping = brake
AUTO_LEAD = True         # learn how far it coasts and stop that much early next time
TOLERANCE = 15           # counts past the target that are OK; more = back up
FIX_SPEED = 30           # percent, speed for backing up to the target
WHEEL_PINS = (12, 13)    # other motor terminal: forced LOW at the start
# ===========================================================================================


class Count(object):     # from your dc_motor.py
    def __init__(self, A, B):
        self.A = Pin(A, Pin.IN)
        self.B = Pin(B, Pin.IN)
        self.counter = 0
        self.A.irq(self.cb, Pin.IRQ_FALLING | Pin.IRQ_RISING)
        self.B.irq(self.cb, Pin.IRQ_FALLING | Pin.IRQ_RISING)

    def cb(self, msg):
        other, inc = (self.B, 1) if msg == self.A else (self.A, -1)
        self.counter += -inc if msg.value() != other.value() else inc


for _p in WHEEL_PINS:    # cut leftover PWM from main.py loose from the other motor pins
    try:
        PWM(Pin(_p)).deinit()
    except Exception:
        pass
    Pin(_p, Pin.OUT, value=0)

enc = Count(ENC_A, ENC_B)
p1 = PWM(Pin(M1), freq=FREQ_HZ, duty_u16=0)
p2 = PWM(Pin(M2), freq=FREQ_HZ, duty_u16=0)


def stop():
    p1.duty_u16(0)
    p2.duty_u16(0)


def brake():
    if BRAKE_MS > 0:
        p1.duty_u16(65535)
        p2.duty_u16(65535)
        time.sleep_ms(BRAKE_MS)
    stop()


def start(direction, speed):
    duty = int(speed * 65535 / 100)
    if direction:
        p1.duty_u16(duty)
        p2.duty_u16(0)
    else:
        p1.duty_u16(0)
        p2.duty_u16(duty)


def run_until(direction, done, speed):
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


def main():
    origin = enc.counter
    lead = 0
    pos = lambda: enc.counter - origin
    print("Auto drop test:", N_DROPS, "drops of", COUNTS, "counts")
    for step in range(1, N_DROPS + 1):
        goal = step * COUNTS
        t0 = time.ticks_ms()
        ok = run_until(OUT_DIRECTION, lambda: pos() >= goal - lead, SPEED)
        stopped = pos()
        brake()
        time.sleep_ms(100)
        coasted = pos()
        if not ok:
            if stopped < 0:
                print("  counting DOWN while pushing out: swap ENC_A and ENC_B")
            print("stopping the test after drop", step)
            break
        fixed = ""
        if coasted > goal + TOLERANCE:                   # went too far: back up slowly
            run_until(1 - OUT_DIRECTION, lambda: pos() <= goal, FIX_SPEED)
            brake()
            fixed = " | backed up to %d" % pos()
        if AUTO_LEAD:
            lead = max(0, min(COUNTS // 2, lead + coasted - goal))
        print("drop %d/%d: goal %d | stopped %d | coasted to %d (%+d)%s | %d ms"
              % (step, N_DROPS, goal, stopped, coasted, coasted - goal, fixed,
                 time.ticks_diff(time.ticks_ms(), t0)))
        if step < N_DROPS:
            time.sleep_ms(BETWEEN_MS)
    print("done. final position", pos(), "| ideal", N_DROPS * COUNTS)


try:
    main()
finally:
    stop()
