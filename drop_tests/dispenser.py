# dispenser.py - AUTOBOT ESP32 (MicroPython). The marble dispenser: a DC motor with an
# encoder (your dc_motor.py Count + Motor classes). Used by main.py and drop_test.py,
# so the test drops exactly the same way the mission does.
#
#   d = Dispenser(m1, m2, enc_a, enc_b, counts=6000, out_direction=0, ...)
#   await d.drop()        # push DISP_COUNTS out, wait, pull back to where it started
#   await d.jog(500)      # move 500 counts out (negative = in), for testing

from machine import Pin, PWM
from time import ticks_ms, ticks_diff

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio


class Count(object):
    def __init__(self, A, B):
        self.A = Pin(A, Pin.IN)
        self.B = Pin(B, Pin.IN)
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
                 counts=6000, pause_ms=500, timeout_ms=4000):
        self.enc = Count(enc_a, enc_b)
        self.M1 = PWM(Pin(m1), freq=freq, duty_u16=0)
        self.M2 = PWM(Pin(m2), freq=freq, duty_u16=0)
        self.speed = speed
        self.out_direction = out_direction
        self.counts = counts
        self.pause_ms = pause_ms
        self.timeout_ms = timeout_ms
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
        if moved > 0:
            await self.run_until(1 - out_dir, lambda: self.pos() <= start)
        elif moved < 0:
            await self.run_until(1 - out_dir, lambda: self.pos() >= start)
        print("dispenser: back at", self.pos(), "(start", start, ")")
        return moved
