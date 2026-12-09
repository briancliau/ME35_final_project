# dispense_check_buzzer.py - AUTOBOT ESP32 (MicroPython).
# Reads each marble's color from the OpenMV camera (I2C), checks it against ORDER, then:
#   right color -> happy sound, dispense, move on to the next color in ORDER
#   wrong color -> WRONG_SOUND on the buzzer FIRST, then dispense it (it is thrown out)
#                  and keep waiting for the color ORDER still needs
#   empty       -> no sound, just keep turning the dispenser until a marble shows up
#
# Copy to the ESP32 next to marble_eye.py and buzzer.py (your file: buzzer on GPIO 23).
# The OpenMV cam runs openmv/main.py (P4 -> GPIO22 SCL, P5 -> GPIO21 SDA, GND, pull-ups).
# Stop main.py, then run this file. Ctrl-C stops it (motor off, buzzer off).
#
# Assumes the camera looks at the marble that comes out on the NEXT dispenser step.

import time
import uasyncio as asyncio
from machine import Pin, PWM
from marble_eye import MarbleEye
import buzzer

# ===================== SETTINGS =====================
ORDER = ("black", "red", "red", "green", "blue")   # the colors needed, in order
WRONG_SOUND = "mad"      # buzzer.py sound for a wrong marble: "annoyed", "mad" or "sad"
RIGHT_SOUND = "happy"    # sound for a right marble (None = silent)
DISPENSE_WRONG = True    # True = buzz, then dispense the wrong marble anyway (it's thrown out)
                         # False = buzz and stop the test
MAX_DROPS = 20           # stop after this many marble dispenses in total (right + wrong)
MAX_EMPTY_STEPS = 12     # stop after this many empty steps IN A ROW (dispenser is out of marbles)
SETTLE_MS = 600          # the camera must report the same color this long before we trust it
MIN_VOTES = 6            # camera votes (of 9) needed
NO_MARBLE_MS = 10000     # give up if the camera can't name a color (unknown) for this long
BETWEEN_MS = 1000        # pause after each dispense (marble rolls off, next one settles)
DEBUG_CAMERA = True      # print every change in what the camera sends (color, votes, LAB)
UNKNOWN_AS_EMPTY = False # True = treat "unknown" like "empty" (keep turning) instead of waiting

# Dispenser (Brian's wiring: L298N on 18/19, encoder 32/33, 2026-12-07)
M1, M2 = 18, 19          # dispenser motor: L298N inputs on GPIO 18/19
ENC_A, ENC_B = 32, 33    # encoder on GPIO 32/33
ENC_PULL_UP = True       # internal pull-ups on the encoder pins (less noise)
FREQ_HZ = 50             # same as drop_only_test.py (the coast numbers were measured at 50 Hz)
SPEED = 50
OUT_DIRECTION = 0        # 0 = pushes OUT with the L298N wiring (Brian, 2026-12-07)
COUNTS = 645             # encoder counts for one marble (Brian: c 645)
TIMEOUT_MS = 4000
BRAKE_MS = 150
AUTO_LEAD = True
TOLERANCE = 60
START_LEAD = 400         # first guess of the coast (Brian's L298N run: ~400)
FIX_SPEED = 70           # backing-up speed (30% was too weak on the L298N)
BACK_UP = True           # back up when more than TOLERANCE past the target
SLOW_ZONE = 0            # last counts before the target at SLOW_SPEED (0 = off, as in drop_only_test.py)
SLOW_SPEED = 35          # percent; raise it if the motor stalls near the target

PRESPIN_STEPS = 2        # dispenser steps before the first camera read (2 spins to line up)
# ====================================================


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



enc = Count(ENC_A, ENC_B)
p1 = PWM(Pin(M1), freq=FREQ_HZ, duty_u16=0)
p2 = PWM(Pin(M2), freq=FREQ_HZ, duty_u16=0)


def stop():
    p1.duty_u16(0)
    p2.duty_u16(0)


async def brake():
    if BRAKE_MS > 0:
        p1.duty_u16(65535)
        p2.duty_u16(65535)
        await asyncio.sleep_ms(BRAKE_MS)
    stop()


def start(direction, speed):
    duty = int(speed * 65535 / 100)
    if direction:
        p1.duty_u16(duty)
        p2.duty_u16(0)
    else:
        p1.duty_u16(0)
        p2.duty_u16(duty)


async def run_until(direction, done, speed):
    t0 = time.ticks_ms()
    start(direction, speed)
    try:
        while not done():
            if time.ticks_diff(time.ticks_ms(), t0) > TIMEOUT_MS:
                print("  TIMEOUT at", enc.counter, "- jammed, wrong pins, or encoder not counting")
                if enc.counter < -20:
                    print("  (encoder counts DOWN while pushing out: swap ENC_A and ENC_B)")
                return False
            await asyncio.sleep_ms(2)
        return True
    finally:
        stop()


class Dispenser:
    """One marble per step. Slots sit every COUNTS on the encoder; each step drives to the
    next slot that is at least half a slot ahead, so it never skips a step by "already
    being there" and an overshoot can't add up."""
    def __init__(self):
        self.origin = enc.counter
        self.n = 0
        self.n_marbles = 0        # steps that had a marble in them (main() takes off empty ones)
        self.lead = START_LEAD

    def pos(self):
        return enc.counter - self.origin

    async def step(self):
        self.n += 1
        self.n_marbles += 1
        start_pos = self.pos()
        slot = (start_pos + COUNTS // 2) // COUNTS + 1          # next slot at least half a slot ahead
        goal = slot * COUNTS
        stop_at = goal - self.lead
        t0 = time.ticks_ms()
        ok = True
        if SLOW_ZONE > 0 and stop_at - SLOW_ZONE > start_pos:
            ok = await run_until(OUT_DIRECTION, lambda: self.pos() >= stop_at - SLOW_ZONE, SPEED)
        if ok:
            ok = await run_until(OUT_DIRECTION, lambda: self.pos() >= stop_at,
                                 SLOW_SPEED if SLOW_ZONE > 0 else SPEED)
        stopped = self.pos()
        await brake()
        await asyncio.sleep_ms(100)
        coasted = self.pos()
        print("  step: from %d -> goal %d | motor cut at %d | coasted to %d (%+d) | %d ms"
              % (start_pos, goal, stopped, coasted, coasted - goal, time.ticks_diff(time.ticks_ms(), t0)))
        if not ok:
            return False
        if BACK_UP and coasted > goal + TOLERANCE:
            back_lead = (coasted - goal) // 3              # it coasts backwards too
            await run_until(1 - OUT_DIRECTION, lambda: self.pos() <= goal + back_lead, FIX_SPEED)
            await brake()
            print("  backed up to", self.pos())
        if AUTO_LEAD:
            self.lead = max(0, min(COUNTS - 50, self.lead + (coasted - goal) // 2))
        return True


async def read_marble(eye):
    """Wait until the camera reports the same color (or "empty") for SETTLE_MS.
    Returns it, or None if the camera only says unknown / nothing for NO_MARBLE_MS."""
    t0 = time.ticks_ms()
    first, since = None, 0
    last = None
    while time.ticks_diff(time.ticks_ms(), t0) < NO_MARBLE_MS:
        if DEBUG_CAMERA:
            s = eye.read()
            name, votes = (s["color"], s["votes"]) if s else (None, 0)
            key = (name, votes)
            if key != last:
                last = key
                print("    cam:", "no answer" if s is None else
                      "%s %d/9 LAB %s" % (name, votes, s["lab"]))
        else:
            name, votes = eye.read_color()
        c = name if (name and votes >= MIN_VOTES) else None
        if c == "unknown":
            c = "empty" if UNKNOWN_AS_EMPTY else None
        if c and c == first:
            if time.ticks_diff(time.ticks_ms(), since) >= SETTLE_MS:
                return c
        else:
            first, since = c, time.ticks_ms()
        await asyncio.sleep_ms(100)
    return None


async def sound(name):
    """Play a buzzer.py sound and wait until it has finished."""
    if name:
        await buzzer._run(buzzer.SOUNDS[name])


async def main():
    eye = MarbleEye()
    for _ in range(10):
        if eye.ping():
            break
        await asyncio.sleep_ms(500)
    else:
        print("Camera not answering on I2C. Check: OpenMV script running, GPIO22-P4, GPIO21-P5,"
              " GND, pull-ups. I2C scan:", [hex(a) for a in eye.scan()])
        await sound("sad")
        return

    d = Dispenser()
    for i in range(PRESPIN_STEPS):
        print("pre-spin %d/%d" % (i + 1, PRESPIN_STEPS))
        if not await d.step():
            print("dispenser problem during pre-spin: stopping")
            await sound("sad")
            return
        await asyncio.sleep_ms(BETWEEN_MS)
    d.n_marbles = 0               # pre-spin steps don't count toward MAX_DROPS
    need = 0                      # index in ORDER of the next color we need
    wrong = 0
    empties = 0                   # empty steps in a row
    log = []
    print("Order:", ", ".join(ORDER))
    while need < len(ORDER) and d.n_marbles < MAX_DROPS:
        want = ORDER[need]
        print("[%d/%d] need %s" % (need + 1, len(ORDER), want))
        seen = await read_marble(eye)
        if seen is None:
            print("  camera can't tell the color for %d s: stopping" % (NO_MARBLE_MS // 1000))
            await sound("sad")
            break
        if seen == "empty":
            empties += 1
            if empties > MAX_EMPTY_STEPS:
                print("  empty %d times in a row: out of marbles? stopping" % MAX_EMPTY_STEPS)
                await sound("sad")
                break
            print("  empty -> turning on (%d)" % empties)
            d.n_marbles -= 1                      # an empty step is not a marble
        elif seen == want:
            empties = 0
            print("  camera:", seen, "-> RIGHT")
            log.append((want, seen, "ok"))
            await sound(RIGHT_SOUND)
            need += 1
        else:
            empties = 0
            wrong += 1
            print("  camera:", seen, "-> WRONG (need %s)" % want)
            log.append((want, seen, "WRONG"))
            await sound(WRONG_SOUND)              # buzzer BEFORE dispensing
            if not DISPENSE_WRONG:
                print("stopping (DISPENSE_WRONG = False)")
                break
        if not await d.step():
            print("dispenser problem: stopping")
            await sound("sad")
            break
        await asyncio.sleep_ms(BETWEEN_MS)

    print("")
    print("RESULT: %d of %d right, %d wrong marbles thrown out" % (need, len(ORDER), wrong))
    for want, seen, res in log:
        print("  need %-6s camera %-8s %s" % (want, seen, res))
    if need == len(ORDER):
        await sound("happy")


try:
    asyncio.run(main())
finally:
    stop()
    buzzer.buzzer.duty_u16(0)
    asyncio.new_event_loop()
