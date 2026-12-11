# dispenser.py - AUTOBOT ESP32 (MicroPython). The marble dispenser: a DC motor with an
# encoder (your dc_motor.py Count + Motor classes). Used by main.py and drop_test.py,
# so the test drops exactly the same way the mission does.
#
#   d = Dispenser(m1, m2, enc_a, enc_b, counts=6000, out_direction=0, ...)
#   await d.drop()        # push DISP_COUNTS out, wait, pull back to where it started
#   await d.jog(500)      # move 500 counts out (negative = in), for testing
#
# SlotDispenser (bottom of this file) is the rotary one-marble-per-step dispenser the
# mission uses now (main.py).

from machine import Pin, PWM
from time import ticks_ms, ticks_diff

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio


class Count(object):
    def __init__(self, A, B, pull=None):
        self.A = Pin(A, Pin.IN, pull)
        self.B = Pin(B, Pin.IN, pull)
        self.counter = 0
        self.A.irq(self.cb, Pin.IRQ_FALLING | Pin.IRQ_RISING)
        self.B.irq(self.cb, Pin.IRQ_FALLING | Pin.IRQ_RISING)

    def cb(self, msg):
        other, inc = (self.B, 1) if msg == self.A else (self.A, -1)
        self.counter += -inc if msg.value() != other.value() else inc

    def value(self):
        return self.counter


class Dispenser:
    def __init__(self, m1, m2, enc_a, enc_b, freq=50, speed=50, out_direction=0,
                 counts=6000, pause_ms=500, timeout_ms=6000, return_back=True):
        self.enc = Count(enc_a, enc_b)
        self.M1 = PWM(Pin(m1), freq=freq, duty_u16=0)
        self.M2 = PWM(Pin(m2), freq=freq, duty_u16=0)
        self.speed = speed
        self.out_direction = out_direction
        self.counts = counts
        self.pause_ms = pause_ms
        self.timeout_ms = timeout_ms
        self.return_back = return_back   # False = only push out, never pull back
        self.stop()

    def pos(self):
        return self.enc.value()

    def stop(self):
        self.M1.duty_u16(0)
        self.M2.duty_u16(0)

    def start(self, direction=0, speed=50):
        duty = int(speed * 65535 / 100)
        if direction:
            self.M1.duty_u16(duty)
            self.M2.duty_u16(0)
        else:
            self.M1.duty_u16(0)
            self.M2.duty_u16(duty)

    async def run_until(self, direction, done):
        """Run until done() is True or the timeout hits. True = got there."""
        t0 = ticks_ms()
        self.start(direction, self.speed)
        try:
            while not done():
                if ticks_diff(ticks_ms(), t0) > self.timeout_ms:
                    print("dispenser: timeout at", self.pos(),
                          "(jammed, wrong pins, or encoder not counting)")
                    return False
                await asyncio.sleep_ms(5)
            return True
        finally:
            self.stop()

    async def jog(self, counts):
        """Move `counts` encoder counts: > 0 = out, < 0 = in."""
        start = self.pos()
        direction = self.out_direction if counts > 0 else 1 - self.out_direction
        await self.run_until(direction, lambda: abs(self.pos() - start) >= abs(counts))
        print("dispenser: moved", self.pos() - start, "counts, now at", self.pos())

    async def drop(self):
        """Push the marble out (self.counts), wait, then pull back to the start position.
        Uses >= / <= instead of dc_motor.py's != so it can't run forever if it skips a count.
        Works whichever way the encoder counts."""
        start = self.pos()
        out_dir = self.out_direction
        await self.run_until(out_dir, lambda: abs(self.pos() - start) >= self.counts)
        moved = self.pos() - start
        print("dispenser: out", moved, "counts")
        await asyncio.sleep_ms(self.pause_ms)
        if not self.return_back:
            return moved
        if moved > 0:
            await self.run_until(1 - out_dir, lambda: self.pos() <= start)
        elif moved < 0:
            await self.run_until(1 - out_dir, lambda: self.pos() >= start)
        print("dispenser: back at", self.pos(), "(start", start, ")")
        return moved


# ---------------------------------------------------------------------
# SlotDispenser: the rotary dispenser, one marble per step.
#
# Changes from the old version (why it was inaccurate):
#  1. Counts with the ESP32's hardware pulse counter (machine.Encoder, MicroPython 1.25+)
#     instead of Python pin interrupts. The old Count class runs as a *soft* IRQ, so with
#     BLE + Wi-Fi + asyncio busy it runs late, reads the pins after they've changed, and
#     drops or mis-signs counts. Falls back to the old Count if the firmware is too old.
#  2. Two-speed approach: fast until SLOW_ZONE counts before the slot, then crawl in and
#     brake. Coasting from a crawl is small and repeatable, unlike coasting from 50 %.
#  3. Never reverses (back_up=False by default): backing up a revolver that a ramp feeds
#     can pinch a marble. If it overshoots, the next step still aims at the right absolute
#     slot, so the error can't add up.
#  4. PWM default 1000 Hz. At 50 Hz the motor gets 10 ms kicks, so it jerks and coasts
#     a different amount each time. (main.py passes DISP_FREQ_HZ = 50: change it to 1000.)
#
#   d = SlotDispenser(18, 19, 32, 33, counts=645)
#   await d.step()        # one slot forward: the marble the camera sees comes out
# ---------------------------------------------------------------------
def make_encoder(enc_a, enc_b, pull_up=True, unit=0):
    pull = Pin.PULL_UP if pull_up else None
    try:
        from machine import Encoder
        enc = Encoder(unit, Pin(enc_a, Pin.IN, pull), Pin(enc_b, Pin.IN, pull), phases=4)
        print("dispenser: hardware encoder (PCNT unit %d)" % unit)
        return enc.value
    except (ImportError, TypeError, ValueError, OSError) as e:
        print("dispenser: no machine.Encoder (%s), using pin IRQs - update MicroPython!" % e)
        return Count(enc_a, enc_b, pull).value


class SlotDispenser:
    def __init__(self, m1, m2, enc_a, enc_b, freq=1000, speed=50, out_direction=0,
                 counts=645, timeout_ms=6000, brake_ms=150, auto_lead=True, tolerance=40,
                 start_lead=80, fix_speed=70, back_up=False, enc_pull_up=True,
                 slow_speed=30, slow_zone=400, counts_sign=1,
                 stall_ms=120, stall_counts=8, offset=0):
        self._read = make_encoder(enc_a, enc_b, enc_pull_up)
        self.M1 = PWM(Pin(m1), freq=freq, duty_u16=0)
        self.M2 = PWM(Pin(m2), freq=freq, duty_u16=0)
        self.speed = speed
        self.slow_speed = slow_speed   # lowest % that still turns the loaded chamber (TUNE)
        self.slow_zone = slow_zone     # start crawling this many counts before the slot
        self.out_direction = out_direction
        self.counts = counts           # counts per slot = (counts per chamber rev) / 6
        self.counts_sign = counts_sign # -1 if the encoder counts down when pushing out
        self.timeout_ms = timeout_ms
        self.brake_ms = brake_ms
        self.auto_lead = auto_lead
        self.tolerance = tolerance
        self.lead = min(start_lead, slow_zone - 10)  # how far it coasts from slow_speed after braking (learned)
        self.fix_speed = fix_speed
        self.back_up = back_up
        self.origin = self._raw()
        self.n = 0                     # steps done
        self.slot = 0                  # absolute slot we're at
        self.last_landed = None
        self.offset = offset           # + = every stop goes further, - = stops earlier (counts)
        self.stall_ms = stall_ms       # check progress this often while crawling
        self.stall_counts = stall_counts  # moved less than this = stalling, push harder
        self.hold()                    # brake on from the start

    def _raw(self):
        return self.counts_sign * self._read()

    def pos(self):
        return self._raw() - self.origin

    def stop(self):
        self.M1.duty_u16(0)
        self.M2.duty_u16(0)

    def hold(self):
        # L298N: both inputs high (with ENA high/jumpered) shorts the motor = brake.
        # Left ON between steps so the marbles' weight can't roll the chamber on its own.
        # No current flows while the motor is still, so holding it is safe.
        self.M1.duty_u16(65535)
        self.M2.duty_u16(65535)

    async def brake(self):
        self.hold()
        if self.brake_ms > 0:
            await asyncio.sleep_ms(self.brake_ms)

    def start(self, direction, speed):
        duty = int(speed * 65535 / 100)
        if direction:
            self.M1.duty_u16(duty)
            self.M2.duty_u16(0)
        else:
            self.M1.duty_u16(0)
            self.M2.duty_u16(duty)

    async def run_until(self, direction, done, speed, t0=None):
        t0 = ticks_ms() if t0 is None else t0
        self.start(direction, speed)
        try:
            while not done():
                if ticks_diff(ticks_ms(), t0) > self.timeout_ms:
                    print("dispenser: TIMEOUT at", self.pos(), "- jammed, wrong pins, or encoder not counting")
                    if self.pos() < -20:
                        print("dispenser: encoder counts DOWN while pushing out: set counts_sign=-1")
                    return False
                await asyncio.sleep_ms(1)
            return True
        finally:
            self.stop()

    async def crawl_to(self, target, t0):
        """Crawl forward until pos >= target. If it stops moving (friction / a marble
        rubbing), push harder in steps of 10 % up to fix_speed, then ease back.
        Returns (ok, position where the power was cut)."""
        d = self.out_direction
        speed = self.slow_speed
        self.start(d, speed)
        last_pos, last_t = self.pos(), ticks_ms()
        try:
            while self.pos() < target:
                now = ticks_ms()
                if ticks_diff(now, t0) > self.timeout_ms:
                    print("dispenser: TIMEOUT at", self.pos(), "- really jammed (check for a stuck marble)")
                    return False, self.pos()
                if ticks_diff(now, last_t) >= self.stall_ms:
                    moved = self.pos() - last_pos
                    if moved < self.stall_counts and speed < self.fix_speed:
                        speed = min(self.fix_speed, speed + 10)      # stuck: push harder
                        print("dispenser: slow, boosting to", speed)
                        self.start(d, speed)
                    elif moved > 3 * self.stall_counts and speed > self.slow_speed:
                        speed = max(self.slow_speed, speed - 5)      # moving again: ease off
                        self.start(d, speed)
                    last_pos, last_t = self.pos(), now
                await asyncio.sleep_ms(1)
            return True, self.pos()
        finally:
            self.stop()

    async def step(self):
        """One slot forward. True = got there, False = timeout (jam / wiring)."""
        self.n += 1
        if self.last_landed is not None:
            drift = self.pos() - self.last_landed
            if abs(drift) > 20:
                print("dispenser: WARNING chamber moved %+d counts while stopped "
                      "(rolled by marble weight? check the L298N ENA jumper)" % drift)
        self.slot = max(self.slot + 1, (self.pos() - self.offset + self.counts // 2) // self.counts + 1)
        goal = self.slot * self.counts + self.offset
        t0 = ticks_ms()
        d = self.out_direction
        ok = True
        # fast part
        if self.pos() < goal - self.slow_zone:
            ok = await self.run_until(d, lambda: self.pos() >= goal - self.slow_zone, self.speed, t0)
        tries = 0
        while ok:
            # crawl in, cut early by the learned coast distance
            # first try: cut early by the learned coast; a nudge from standstill barely coasts
            target = goal - self.lead if tries == 0 else goal - 10
            ok, cut = await self.crawl_to(target, t0)
            await self.brake()
            await asyncio.sleep_ms(100)
            landed = self.pos()
            coast = landed - cut
            # learn the coast only from a normal stop (not a stall / not a tiny nudge)
            if ok and self.auto_lead and tries == 0 and coast > 5:
                self.lead = max(0, min(self.slow_zone - 10, (3 * self.lead + coast) // 4))
            err = landed - goal
            print("dispenser step %d: slot %d goal %d landed %d (%+d) coast %d lead %d"
                  % (self.n, self.slot, goal, landed, err, coast, self.lead))
            # stopped short (it stalled): nudge forward again, at most twice
            if not ok or err >= -self.tolerance or tries >= 2:
                break
            tries += 1
            print("dispenser: short by %d, nudging" % -err)
        self.last_landed = self.pos()
        if not ok:
            return False
        if self.back_up and err > self.tolerance:
            await self.run_until(1 - d, lambda: self.pos() <= goal, self.fix_speed)
            await self.brake()
        return True
