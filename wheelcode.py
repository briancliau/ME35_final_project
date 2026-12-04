from encoder import Motor
from time import sleep_ms, ticks_ms, ticks_diff
from machine import Pin, PWM

motor = Motor(Pin(14), Pin(27), 32, 39)   # motor pins, then encoder pins

# CHANGE: counts for ONE WHEEL revolution
COUNTS_PER_REV = 2400
SLOTS = 6

MAX_SPEED = 60    # percent, tune these
MIN_SPEED = 30
KP = 0.5
TOLERANCE = 15    # counts

slots_advanced = 0

def count():
    # read directly, because value() prints every time
    return motor.enc.counter

def drive(forward, speed):
    motor.start(1 if forward else 0, speed)

def move_to(target):
    last_count = count()
    last_move = ticks_ms()
    jams = 0
    try:
        while True:
            error = target - count()

            if abs(error) <= TOLERANCE:
                motor.stop()
                sleep_ms(100)               # let it settle
                if abs(target - count()) <= TOLERANCE:
                    return True
                last_move = ticks_ms()
                continue

            speed = max(MIN_SPEED, min(MAX_SPEED, KP * abs(error)))
            drive(error > 0, speed)

            if abs(count() - last_count) > 5:
                last_count = count()
                last_move = ticks_ms()
            elif ticks_diff(ticks_ms(), last_move) > 300:   # stalled
                jams += 1
                if jams > 3:
                    return False
                drive(error < 0, MAX_SPEED)  # back off
                sleep_ms(100)
                last_move = ticks_ms()
            sleep_ms(2)
    finally:
        motor.stop()

def drop_marble():
    global slots_advanced
    target = round((slots_advanced + 1) * COUNTS_PER_REV / SLOTS)
    if not move_to(target):
        return False
    slots_advanced += 1
    sleep_ms(500)       # let the marble fall
    return True

while True:
    if input("Type d to drop: ") == "d":
        print("Dropped" if drop_marble() else "Jammed")
