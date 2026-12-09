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
                 counts=6000, pause_ms=500, timeout_ms=4000, return_back=True):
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
# SlotDispenser: the rotary dispenser, one marble per step (from dispense_check_buzzer.py).
# Slots sit every `counts` encoder counts. Each step drives to the next slot that is at
# least half a slot ahead, brakes, and learns how far the motor coasts (auto lead), so an
# overshoot can't add up. Used by main.py for the mission.
#
#   d = SlotDispenser(18, 19, 32, 33, counts=645)
#   await d.step()        # one slot forward: the marble the camera sees comes out
# ---------------------------------------------------------------------
class SlotDispenser:
    def __init__(self, m1, m2, enc_a, enc_b, freq=50, speed=50, out_direction=0,
                 counts=645, timeout_ms=4000, brake_ms=150, auto_lead=True, tolerance=60,
                 start_lead=400, fix_speed=70, back_up=True, enc_pull_up=True):
        self.enc = Count(enc_a, enc_b, Pin.PULL_UP if enc_pull_up else None)
        self.M1 = PWM(Pin(m1), freq=freq, duty_u16=0)
        self.M2 = PWM(Pin(m2), freq=freq, duty_u16=0)
        self.speed = speed
        self.out_direction = out_direction
        self.counts = counts
        self.timeout_ms = timeout_ms
        self.brake_ms = brake_ms
        self.auto_lead = auto_lead
        self.tolerance = tolerance
        self.lead = start_lead
        self.fix_speed = fix_speed
        self.back_up = back_up
        self.origin = self.enc.value()
        self.n = 0                     # steps done
        self.stop()

    def pos(self):
        return self.enc.value() - self.origin

    def stop(self):
        self.M1.duty_u16(0)
        self.M2.duty_u16(0)

    async def brake(self):
        if self.brake_ms > 0:
            self.M1.duty_u16(65535)
            self.M2.duty_u16(65535)
            await asyncio.sleep_ms(self.brake_ms)
        self.stop()

    def start(self, direction, speed):
        duty = int(speed * 65535 / 100)
        if direction:
            self.M1.duty_u16(duty)
            self.M2.duty_u16(0)
        else:
            self.M1.duty_u16(0)
            self.M2.duty_u16(duty)

    async def run_until(self, direction, done, speed):
        t0 = ticks_ms()
        self.start(direction, speed)
        try:
            while not done():
                if ticks_diff(ticks_ms(), t0) > self.timeout_ms:
                    print("dispenser: TIMEOUT at", self.pos(), "- jammed, wrong pins, or encoder not counting")
                    if self.pos() < -20:
                        print("dispenser: encoder counts DOWN while pushing out: swap ENC_A and ENC_B")
                    return False
                await asyncio.sleep_ms(2)
            return True
        finally:
            self.stop()

    async def step(self):
        """One slot forward. True = got there, False = timeout (jam / wiring)."""
        self.n += 1
        start_pos = self.pos()
        slot = (start_pos + self.counts // 2) // self.counts + 1
        goal = slot * self.counts
        stop_at = goal - self.lead
        ok = await self.run_until(self.out_direction, lambda: self.pos() >= stop_at, self.speed)
        await self.brake()
        await asyncio.sleep_ms(100)
        coasted = self.pos()
        print("dispenser step %d: goal %d, coasted to %d (%+d)" % (self.n, goal, coasted, coasted - goal))
        if not ok:
            return False
        if self.back_up and coasted > goal + self.tolerance:
            back_lead = (coasted - goal) // 3
            await self.run_until(1 - self.out_direction, lambda: self.pos() <= goal + back_lead,
                                 self.fix_speed)
            await self.brake()
        if self.auto_lead:
            self.lead = max(0, min(self.counts - 50, self.lead + (coasted - goal) // 2))
        return True
