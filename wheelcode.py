from machine import Pin, PWM
from time import sleep_ms, ticks_ms, ticks_diff
import encoder_updated

# ---- Pins: CHANGE to match your wiring ----
MOTOR_PIN_1, MOTOR_PIN_2 = 14, 27
ENC_A, ENC_B = 39, 32
BUTTON_PIN = None          # e.g. 15 for a button to ground; None = use the Shell

COUNTS_PER_REV = 4000      # counts for one full turn of the WHEEL
STEP_DEGREES = 60

MAX_SPEED = 60             # percent
MIN_SPEED = 30
KP = 0.5
TOLERANCE = 15             # counts

enc = encoder_updated.Count(ENC_A, ENC_B)
m1 = PWM(Pin(MOTOR_PIN_1), freq=1000, duty_u16=0)
m2 = PWM(Pin(MOTOR_PIN_2), freq=1000, duty_u16=0)
enc.reset()                # empty slot must be over the hole right now

steps_done = 0

def stop():
    m1.duty_u16(0)
    m2.duty_u16(0)

def drive(forward, speed):
    duty = int(speed * 65535 / 100)
    m1.duty_u16(duty if forward else 0)
    m2.duty_u16(0 if forward else duty)

def move_to(target):
    last_count = enc.counter
    last_move = ticks_ms()
    jams = 0
    try:
        while True:
            error = target - enc.counter
            if abs(error) <= TOLERANCE:
                stop()
                sleep_ms(100)
                if abs(target - enc.counter) <= TOLERANCE:
                    return True
                last_move = ticks_ms()
                continue

            speed = max(MIN_SPEED, min(MAX_SPEED, KP * abs(error)))
            drive(error > 0, speed)

            if abs(enc.counter - last_count) > 5:
                last_count = enc.counter
                last_move = ticks_ms()
            elif ticks_diff(ticks_ms(), last_move) > 300:   # stalled
                jams += 1
                if jams > 3:
                    return False
                drive(error < 0, MAX_SPEED)                 # back off
                sleep_ms(100)
                last_move = ticks_ms()
            sleep_ms(2)
    finally:
        stop()

def move_60():
    """Turn the wheel exactly one slot (60 degrees)."""
    global steps_done
    # computed from the total so rounding error never builds up
    target = round((steps_done + 1) * COUNTS_PER_REV * STEP_DEGREES / 360)
    if move_to(target):
        steps_done += 1
        return True
    return False

if BUTTON_PIN is None:
    while True:
        input("Press Enter to move 60 degrees...")
        print("OK" if move_60() else "Jammed")
else:
    button = Pin(BUTTON_PIN, Pin.IN, Pin.PULL_UP)
    while True:
        if button.value() == 0:          # pressed
            print("OK" if move_60() else "Jammed")
            while button.value() == 0:   # wait for release
                sleep_ms(10)
        sleep_ms(20)
