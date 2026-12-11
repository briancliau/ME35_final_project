# tilt_cal_esp.py - run in Thonny ON THE ESP32 (press Stop first so main.py isn't running).
# Battery on. Needs chutes.py on the board (same turn routine as the mission uses).
#
# Park the robot squared up at the middle column (by hand is fine), run this, then type
# commands in Thonny's Shell and watch where the dispenser exit points:
#
#   r 100     turn RIGHT (clockwise) 100 wheel counts
#   l 100     turn LEFT (counter-clockwise) 100 wheel counts
#   r / l     turn by the current TILT_COUNTS
#   b         back to straight (undo all turns since the start / last z)
#   z         call the current position "straight" (zero)
#   1 / 2 / 3 go to column 1 / 2 / 3 the way the mission will (from straight)
#   t 120     set TILT_COUNTS to 120 for this session (then try 1 and 3)
#   s 40      set the turn speed to 40 %
#   q         quit
#
# Find the count where the exit lines up with the left column and with the right column
# (go back to straight with b between tries). Then put that number in chutes.py:
#   TILT_COUNTS = <your number>
# (and TRIM_COUNTS if one side needs a few counts more or less).

import uasyncio as asyncio
from machine import Pin, PWM
import chutes

for p in (18, 19):                         # dispenser motor off
    Pin(p, Pin.OUT, value=0)

# same wiring as main.py
LEFT_PIN_A, LEFT_PIN_B, LEFT_REVERSED = 12, 13, True
RIGHT_PIN_A, RIGHT_PIN_B, RIGHT_REVERSED = 14, 27, False
PWM_FREQ_HZ = 1000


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


left = Motor(LEFT_PIN_A, LEFT_PIN_B, LEFT_REVERSED)
right = Motor(RIGHT_PIN_A, RIGHT_PIN_B, RIGHT_REVERSED)


def set_wheels(l, r):
    left.set(l)
    right.set(r)


def do_turn(signed):
    return asyncio.run(chutes.turn(signed, set_wheels, speed))


speed = chutes.TURN_SPEED
net = 0                                    # signed counts away from straight (+ = clockwise)
print("tilt calibration. TILT_COUNTS = %d, speed %d %%." % (chutes.TILT_COUNTS, speed))
print("commands: r N, l N, b, z, 1, 2, 3, t N, s N, q")
try:
    while True:
        try:
            parts = input("tilt> ").strip().lower().split()
        except EOFError:
            break
        if not parts:
            continue
        cmd = parts[0]
        arg = int(parts[1]) if len(parts) > 1 and parts[1].lstrip("-").isdigit() else None
        if cmd == "q":
            break
        elif cmd in ("r", "l"):
            n = arg if arg is not None else chutes.TILT_COUNTS
            moved = do_turn(n if cmd == "r" else -n)
            net += moved
            print("  moved %+d counts (asked %+d). Now %+d from straight." % (
                moved, n if cmd == "r" else -n, net))
        elif cmd == "b":
            if net:
                moved = do_turn(-net)
                net += moved
            print("  back: now %+d from straight." % net)
        elif cmd == "z":
            net = 0
            print("  this is now 'straight'.")
        elif cmd in ("1", "2", "3"):
            lane = int(cmd)
            if net:
                net += do_turn(-net)               # from straight, like the mission
            want = chutes.counts_for(lane)
            if want:
                net += do_turn(want)
            print("  column %d: now %+d from straight (asked %+d)." % (lane, net, want))
        elif cmd == "t" and arg is not None:
            chutes.TILT_COUNTS = abs(arg)
            print("  TILT_COUNTS = %d (for this session; put it in chutes.py to keep it)" % chutes.TILT_COUNTS)
        elif cmd == "s" and arg is not None:
            speed = max(15, min(80, arg))
            print("  speed = %d %%" % speed)
        else:
            print("  ? commands: r N, l N, b, z, 1, 2, 3, t N, s N, q")
finally:
    set_wheels(0, 0)
    print("stopped. Now %+d counts from straight. Put the count you liked in chutes.py: "
          "TILT_COUNTS = ..." % net)