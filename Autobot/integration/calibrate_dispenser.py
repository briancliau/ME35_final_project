# calibrate_dispenser.py - run once on the autobot (Thonny), nothing else running.
# 1) Prints counts while you turn the chamber by hand: mark it, turn exactly 5 full
#    turns in the dispensing direction, read the number. counts per slot = that / 30.
# 2) Then press Ctrl-C and use the result for DISP_COUNTS in main.py.
from machine import Pin, Encoder
import time

enc = Encoder(0, Pin(32, Pin.IN, Pin.PULL_UP), Pin(33, Pin.IN, Pin.PULL_UP), phases=4)
enc.value(0)
last = None
while True:
    v = enc.value()
    if v != last:
        print(v, "  -> counts/slot if this is 5 turns:", round(abs(v) / 30, 1))
        last = v
    time.sleep_ms(100)
