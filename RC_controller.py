# main.py - RC CAR CONTROLLER ESP32 (MicroPython). Your team's "yeller" code.
# Keep BLE_CEEO.py (Chris Rogers' library) on the board next to it.
#
# Sends the joysticks and buttons to the RC car (rc_car/main.py) as one JSON line:
#     {"jx":..,"jy":..,"ty":..,"c":0/1,"o":0/1}\n
#   jx / jy = drive stick, -100..100 (0 = centre, up = +100)
#   ty      = tilt stick: hold UP = top shelf rises (servo1 -> 0), hold DOWN = it lowers (-> 100)
#   c       = red button (pin 19): close the scoop      o = green button (pin 5): open the scoop
# It only sends when something changes. The car keeps the last values, so holding the tilt
# stick keeps the shelf moving, and letting go of the drive stick (sends 0) stops the car.
#
# Changes from your team's version:
#   * Each message is sent in 20-byte pieces. A BLE notification only carries 20 bytes unless
#     a bigger size is agreed, and a full message is ~45 bytes, so the end could be cut off.
#     The car glues the pieces back together at the newline.
#   * The unused tilt X reading and empty callback were left out; nothing else changed.
 
from BLE_CEEO import Yell
from machine import Pin, ADC
import time
import json
 
NAME = "Rachel"           # must match NAME in rc_car/main.py
 
CHECK_EVERY_MS = 50       # read the sticks 20 times per second
CHANGE = 5                # only send if a stick moved more than this (out of -100..100)
DEADZONE = 10             # within +-10 of centre = exactly 0
CHUNK = 20                # bytes per BLE notification
 
# Joystick limits measured (0-1023 scale)
JOY_LEFT, JOY_RIGHT = 216, 743
JOY_UP, JOY_DOWN = 732, 223          # raw value goes DOWN when pushed up
TILT_UP, TILT_DOWN = 209, 748
 
joy_x = ADC(Pin(25))                 # drive stick X, Grove 4
joy_y = ADC(Pin(33))                 # drive stick Y, Grove 4
tilt_y = ADC(Pin(32))                # tilt stick Y, Grove 6
for a in (joy_x, joy_y, tilt_y):
    a.atten(ADC.ATTN_11DB)           # full 0-3.3 V range
 
btn_close = Pin(19, Pin.IN, Pin.PULL_UP)   # red, pressed = 0
btn_open = Pin(5, Pin.IN, Pin.PULL_UP)     # green, pressed = 0
 
 
def read_raw(adc):
    return adc.read_u16() // 64      # 0-65535 -> 0-1023
 
 
def read_center(adc):
    total = 0
    for _ in range(20):
        total += read_raw(adc)
        time.sleep_ms(10)
    return total // 20
 
 
def to_percent(v, center, low_end, high_end):
    """Raw reading -> -100..100 with 0 at centre; each side scaled on its own."""
    if v >= center:
        out = (v - center) / (high_end - center) * 100
    else:
        out = (v - center) / (center - low_end) * 100
    out = max(-100, min(100, out))
    return 0 if abs(out) < DEADZONE else int(out)
 
 
def send_line(p, text):
    data = (text + "\n").encode()
    for i in range(0, len(data), CHUNK):
        p.send(data[i:i + CHUNK])
        time.sleep_ms(5)
 
 
print("Calibrating... don't touch either joystick")
jcx, jcy, tcy = read_center(joy_x), read_center(joy_y), read_center(tilt_y)
print("Centers:", jcx, jcy, tcy)
 
p = None
try:
    p = Yell(NAME, interval_us=30000, verbose=False)
    while True:
        print("Waiting for the RC car...")
        if p.connect_up():
            print("Connected")
            last_sticks = None
            last_buttons = None
            while p.is_connected:
                jx = to_percent(read_raw(joy_x), jcx, JOY_LEFT, JOY_RIGHT)
                jy = -to_percent(read_raw(joy_y), jcy, JOY_UP, JOY_DOWN)    # up = +100
                ty = -to_percent(read_raw(tilt_y), tcy, TILT_UP, TILT_DOWN)  # up = +100
                sticks = [jx, jy, ty]
                buttons = [1 - btn_close.value(), 1 - btn_open.value()]     # 1 = pressed
                moved = (last_sticks is None
                         or any(abs(n - l) > CHANGE or (n == 0 and l != 0)
                                for n, l in zip(sticks, last_sticks))
                         or buttons != last_buttons)
                if moved:
                    msg = json.dumps({"jx": jx, "jy": jy, "ty": ty,
                                      "c": buttons[0], "o": buttons[1]}).replace(" ", "")
                    try:
                        send_line(p, msg)
                        last_sticks, last_buttons = sticks, buttons
                        print("Sent:", sticks, buttons)
                    except OSError:
                        print("BLE busy, will retry")
                        time.sleep_ms(50)
                time.sleep_ms(CHECK_EVERY_MS)
            print("Lost connection")
        time.sleep_ms(500)
finally:
    if p:
        p.disconnect()
 