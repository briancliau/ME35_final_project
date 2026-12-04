# openmv_marble_color.py
# Runs on the OpenMV Cam RT1062. Save it to the camera as main.py to run on power-up.
#
# Looks at a fixed box (ROI) in the image where the marble sits, works out its
# color, and answers the ESP32 over UART. It can TRAIN itself on the real marbles,
# without the IDE: see "TRAINING" below and the README.
#
# NOTE: OpenMV cannot run OpenCV. It uses its own MicroPython image library
# (sensor + image): get_statistics() gives the LAB color of a region.
#
# UART protocol (plain text, one line each, ends with "\n"):
#   ESP32 -> cam   "COLOR?"        cam -> ESP32  "COLOR <name> <votes>"   e.g. "COLOR red 7"
#                                                name is a trained color, "empty" or "unknown"
#   ESP32 -> cam   "LAB?"          cam -> ESP32  "LAB <L> <A> <B>"        median LAB in the ROI
#   ESP32 -> cam   "PING"          cam -> ESP32  "PONG"
#   ESP32 -> cam   "TRAIN <name>"  cam -> ESP32  "TRAINED <name> <L> <A> <B>"
#                                  learns the marble in the holder right now, saves it
#   ESP32 -> cam   "TRAIN"         cam -> ESP32  "TRAINING" ... then "TRAINED ALL" (or "ERR ...")
#                                  runs the full guided training (about a minute)
#   anything else                  cam -> ESP32  "ERR <what it got>"
#
# TRAINING (three ways to start it, all do the same guided session):
#   1. Set TRAIN_ON_START = True below and press Run in the OpenMV IDE.
#   2. Wire a pushbutton from TRAIN_PIN to GND and hold it for 1 s (any time,
#      or while powering up).
#   3. Send "TRAIN" over UART from the ESP32.
# The session asks for each color in TRAIN_ORDER. For each one it prints
# "Put RED in the holder... sampling in 10 s" (and blinks the board LED in that
# color), then averages SAMPLE_FRAMES frames. A button press skips the wait.
# The result is saved to colors.json on the camera and loaded at every boot.

import time
import json
import sensor
from machine import UART

# =====================================================================
# SETTINGS - everything you may want to change is in this block
# =====================================================================

# ---------- Training ----------
TRAIN_ON_START = False       # True: run guided training as soon as the script starts
TRAIN_ORDER = ("empty", "red", "blue", "green", "black")   # "empty" must be first
TRAIN_WAIT_S = 10            # seconds to swap the marble before each sample
SAMPLE_FRAMES = 20           # frames averaged per color
TRAIN_PIN = None             # e.g. "P0": pushbutton between this pin and GND. None = no button.
                             # GUESS: I don't think the RT1062 has a free user button, so wire one.
COLORS_FILE = "colors.json"  # saved on the camera's flash (or SD card if one is inserted)
PRINT_LAB = True             # print live LAB + guess to the IDE terminal twice a second

# ---------- UART ----------
UART_ID = 1                  # GUESS: on the RT1062, UART 1 is P4 = TX, P5 = RX. Check the pinout card.
BAUD = 115200                # must match ESP32 side

# ---------- Camera ----------
FRAME_SIZE = sensor.QVGA     # 320 x 240
# Box (x, y, w, h) where the marble sits. Keep it SMALLER than the marble so the
# grey ground around it is not inside the box. GUESS: 30x30 in the middle.
ROI = (145, 105, 30, 30)

# ---------- Colors ----------
# Used only until you train (or if colors.json is missing / broken). GUESSES.
DEFAULT_COLORS = {
    "empty": (65,   0,   0),    # light grey ground / empty holder
    "red":   (24, 39, 28),
    "green": (19, -24,  22),
    "blue":  (13,  9, -30),
    "black": (5,   -4,   2),
}
# How much each LAB part counts in the distance. Brightness (L) changes with
# shadows and marble position, so the color parts (A, B) count more. L still
# matters: it is the only thing that separates black from the grey ground.
L_WEIGHT = 0.5
AB_WEIGHT = 2.0
# If the closest color is farther than this (weighted distance), answer "unknown".
MAX_DIST = 30
# After training, warn if two colors are closer than this (they may get confused).
MIN_SEPARATION = 15
# A color must win this many of the last VOTE_FRAMES frames to be reported.
VOTE_FRAMES = 9
MIN_VOTES = 6
# =====================================================================

# What the board LED shows while asking for each color (no IDE needed).
LED_HINT = {
    "empty": ("red", "green"),            # yellow
    "red":   ("red",),
    "green": ("green",),
    "blue":  ("blue",),
    "black": ("red", "green", "blue"),    # white
}


# ---------------------------------------------------------------------
# Small helpers that work on old and new OpenMV firmware
# ---------------------------------------------------------------------
def _v(x):
    """Newer firmware: stats values are ints. Older: they are methods."""
    return x() if callable(x) else x


_leds = {}


def _init_leds():
    try:
        from machine import LED                     # newer firmware
        for c in ("red", "green", "blue"):
            _leds[c] = LED("LED_" + c.upper())
        return
    except Exception:
        pass
    try:
        import pyb                                  # older firmware
        for i, c in enumerate(("red", "green", "blue")):
            _leds[c] = pyb.LED(i + 1)
    except Exception:
        pass                                        # no LED: training still works


def led(names=()):
    for c, l in _leds.items():
        try:
            if c in names:
                l.on()
            else:
                l.off()
        except Exception:
            pass


_btn = None


def _init_button():
    global _btn
    if TRAIN_PIN is None:
        return
    try:
        from machine import Pin
        _btn = Pin(TRAIN_PIN, Pin.IN, Pin.PULL_UP)
    except Exception as e:
        print("TRAIN_PIN", TRAIN_PIN, "not usable:", e)


def button_down():
    return _btn is not None and _btn.value() == 0


def wait_release():
    while button_down():
        time.sleep_ms(20)


# ---------------------------------------------------------------------
# Camera: exposure / gain / white balance are locked so brightness is the
# same every time. Training saves the locked values with the colors.
# ---------------------------------------------------------------------
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(FRAME_SIZE)
sensor.skip_frames(time=2000)
clock = time.clock()

cam_settings = {}


def apply_camera(c):
    """Turn off all 'auto' and use the given values (missing ones: keep current)."""
    try:
        if "exposure_us" in c:
            sensor.set_auto_exposure(False, exposure_us=int(c["exposure_us"]))
        else:
            sensor.set_auto_exposure(False)
    except Exception as e:
        print("exposure lock:", e)
    try:
        if "gain_db" in c:
            sensor.set_auto_gain(False, gain_db=c["gain_db"])
        else:
            sensor.set_auto_gain(False)
    except Exception as e:
        print("gain lock:", e)
    try:
        if "rgb_gain_db" in c:
            sensor.set_auto_whitebal(False, rgb_gain_db=tuple(c["rgb_gain_db"]))
        else:
            sensor.set_auto_whitebal(False)
    except Exception as e:
        print("white balance lock:", e)
    sensor.skip_frames(time=300)


def read_camera():
    """The values the camera is using right now."""
    c = {}
    try:
        c["exposure_us"] = sensor.get_exposure_us()
    except Exception:
        pass
    try:
        c["gain_db"] = sensor.get_gain_db()
    except Exception:
        pass
    try:
        c["rgb_gain_db"] = list(sensor.get_rgb_gain_db())
    except Exception:
        pass
    return c


def auto_adjust_and_lock(ms=2000):
    """Let the camera pick exposure + white balance (on the grey ground), then freeze it."""
    global cam_settings
    try:
        sensor.set_auto_gain(True)
        sensor.set_auto_exposure(True)
        sensor.set_auto_whitebal(True)
    except Exception as e:
        print("auto on:", e)
    sensor.skip_frames(time=ms)
    cam_settings = read_camera()
    apply_camera(cam_settings)
    print("Camera locked:", cam_settings)


# ---------------------------------------------------------------------
# Colors file
# ---------------------------------------------------------------------
colors = {}


def load_colors():
    """Load colors.json. Returns True if it was there and usable."""
    global colors, cam_settings
    try:
        with open(COLORS_FILE) as f:
            data = json.load(f)
        c = {}
        for name, lab in data["colors"].items():
            c[name] = (lab[0], lab[1], lab[2])
        if not c:
            raise ValueError("no colors in file")
        colors = c
        cam_settings = data.get("camera", {})
        print("Loaded", COLORS_FILE, ":", colors)
        return True
    except Exception as e:
        print("No usable", COLORS_FILE, "(" + str(e) + "), using DEFAULT_COLORS")
        colors = dict(DEFAULT_COLORS)
        return False


def save_colors():
    data = {"colors": {}, "camera": cam_settings}
    for name, lab in colors.items():
        data["colors"][name] = [round(lab[0], 1), round(lab[1], 1), round(lab[2], 1)]
    with open(COLORS_FILE, "w") as f:
        json.dump(data, f)
    try:
        import os
        os.sync()
    except Exception:
        pass
    print("Saved", COLORS_FILE)


# ---------------------------------------------------------------------
# Measuring and classifying
# ---------------------------------------------------------------------
def measure(img):
    """Median L, A, B inside the ROI. Median ignores small glare spots on the marble."""
    s = img.get_statistics(roi=ROI)
    return (_v(s.l_median), _v(s.a_median), _v(s.b_median))


def dist(p, q):
    return (L_WEIGHT * (p[0] - q[0]) ** 2
            + AB_WEIGHT * (p[1] - q[1]) ** 2
            + AB_WEIGHT * (p[2] - q[2]) ** 2) ** 0.5


def classify(lab):
    """Nearest trained color, or 'unknown' if nothing is close enough."""
    best, best_d = "unknown", None
    for name, ref in colors.items():
        d = dist(lab, ref)
        if best_d is None or d < best_d:
            best, best_d = name, d
    if best_d is None or best_d > MAX_DIST:
        return "unknown", best_d or 0
    return best, best_d


def r3(lab):
    """LAB tuple rounded to ints, for printing with %d."""
    return (int(round(lab[0])), int(round(lab[1])), int(round(lab[2])))


def sample(n=SAMPLE_FRAMES):
    """Average LAB over n frames (each frame's value is the median in the ROI)."""
    tl = ta = tb = 0
    for _ in range(n):
        img = sensor.snapshot()
        l, a, b = measure(img)
        img.draw_rectangle(ROI, color=(255, 255, 0))
        tl += l
        ta += a
        tb += b
    return (tl / n, ta / n, tb / n)


# ---------------------------------------------------------------------
# Training
# ---------------------------------------------------------------------
def wait_for_user(name):
    """Countdown (live picture in the IDE, LED blinking). Button press = go now."""
    print("")
    if name == "empty":
        print(">>> Leave the holder EMPTY (just the grey ground).")
    else:
        print(">>> Put a %s marble in the holder." % name.upper())
    deadline = time.ticks_add(time.ticks_ms(), TRAIN_WAIT_S * 1000)
    last_s = -1
    hint = LED_HINT.get(name, ("red", "green", "blue"))
    while True:
        left = time.ticks_diff(deadline, time.ticks_ms())
        if left <= 0:
            break
        if button_down():
            wait_release()
            break
        s = left // 1000 + 1
        if s != last_s:
            last_s = s
            print("    sampling %s in %d s%s" % (name.upper(), s,
                  " (or press the button)" if _btn else ""))
        led(hint if (left // 250) % 2 else ())       # blink the hint color
        img = sensor.snapshot()
        img.draw_rectangle(ROI, color=(0, 255, 0))
    led(())                                           # LED off: it could tint the marble


def train_one(name):
    """Learn whatever is in the holder right now as `name`, and save."""
    global cam_settings
    lab = sample()
    colors[name] = lab
    if not cam_settings:              # first training ever: remember the locked camera values
        cam_settings = read_camera()
    save_colors()
    print("Trained %s = (%d, %d, %d)" % ((name,) + r3(lab)))
    return lab


def check_separation():
    names = list(colors)
    ok = True
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            d = dist(colors[names[i]], colors[names[j]])
            if d < MIN_SEPARATION:
                ok = False
                print("WARNING: %s and %s are close (distance %d). Better light or retrain."
                      % (names[i], names[j], int(d)))
    return ok


def train_all():
    global colors
    print("")
    print("========== MARBLE COLOR TRAINING ==========")
    print("Order:", ", ".join(TRAIN_ORDER))
    wait_release()
    new = {}
    for i, name in enumerate(TRAIN_ORDER):
        wait_for_user(name)
        if i == 0:
            # First step (empty holder): let the camera set brightness + white
            # balance on the grey ground, then freeze them for everything else.
            print("    adjusting camera...")
            auto_adjust_and_lock()
        print("    sampling...")
        lab = sample()
        new[name] = lab
        print("    %s = (%d, %d, %d)" % ((name,) + r3(lab)))
        led(LED_HINT.get(name, ()))                   # short flash = done
        time.sleep_ms(300)
        led(())
    colors = new
    save_colors()
    print("")
    print("Learned:")
    for name, lab in colors.items():
        print("   %-6s (%d, %d, %d)" % ((name,) + r3(lab)))
    good = check_separation()
    print("========== TRAINING DONE ==========")
    print("")
    history[:] = []
    for _ in range(3):                                # 3 green blinks = done
        led(("green",) if good else ("red",))
        time.sleep_ms(200)
        led(())
        time.sleep_ms(200)


# ---------------------------------------------------------------------
# Voting: report a color only once it is stable for several frames
# ---------------------------------------------------------------------
history = []


def add_vote(name):
    history.append(name)
    if len(history) > VOTE_FRAMES:
        history.pop(0)


def stable_color():
    """(name, votes). 'unknown' unless one color has at least MIN_VOTES."""
    best, best_n = "unknown", 0
    for name in history:
        n = history.count(name)
        if n > best_n:
            best, best_n = name, n
    if best_n < MIN_VOTES:
        return "unknown", best_n
    return best, best_n


# ---------------------------------------------------------------------
# UART
# ---------------------------------------------------------------------
uart = UART(UART_ID, BAUD, timeout=0)
rx_buf = b""


def send(line):
    uart.write((line + "\n").encode())
    print("->", line)


def handle(raw, lab):
    parts = raw.strip().split()
    if not parts:
        return
    cmd = parts[0].upper()
    if cmd == "COLOR?":
        name, votes = stable_color()
        send("COLOR %s %d" % (name, votes))
    elif cmd == "LAB?":
        send("LAB %d %d %d" % lab)
    elif cmd == "PING":
        send("PONG")
    elif cmd == "TRAIN" and len(parts) == 1:
        send("TRAINING")
        try:
            train_all()
            send("TRAINED ALL")
        except Exception as e:
            send("ERR train " + str(e))
    elif cmd == "TRAIN":
        name = parts[1].lower()
        try:
            l, a, b = r3(train_one(name))
            history[:] = []
            send("TRAINED %s %d %d %d" % (name, l, a, b))
        except Exception as e:
            send("ERR train " + str(e))
    else:
        send("ERR " + raw.strip())


def check_uart(lab):
    """Read whatever bytes arrived; handle each complete line. Never blocks."""
    global rx_buf
    n = uart.any()
    if not n:
        return
    rx_buf += uart.read(n)
    while b"\n" in rx_buf:
        line, rx_buf = rx_buf.split(b"\n", 1)
        try:
            text = line.decode()
        except Exception:                # garbage bytes (e.g. wiring noise at boot)
            print("Bad UART line:", line)
            continue
        handle(text, lab)
    if len(rx_buf) > 64:                 # no newline in 64 bytes -> junk, drop it
        rx_buf = b""


# ---------------------------------------------------------------------
# Start-up and main loop
# ---------------------------------------------------------------------
def main():
    _init_leds()
    _init_button()
    led(())
    if load_colors() and cam_settings:
        apply_camera(cam_settings)       # same brightness as when you trained
        print("Camera set from", COLORS_FILE, ":", cam_settings)
    else:
        cam_settings_now = read_camera()
        apply_camera(cam_settings_now)   # lock whatever auto picked
        print("Camera locked (not trained yet):", cam_settings_now)

    if TRAIN_ON_START or button_down():
        train_all()

    print("Marble color cam ready. Colors:", ", ".join(colors))
    last_print = time.ticks_ms()
    press_start = None
    while True:
        clock.tick()
        img = sensor.snapshot()
        lab = measure(img)
        name, d = classify(lab)
        add_vote(name)
        img.draw_rectangle(ROI, color=(0, 255, 0))   # shows the ROI in the IDE

        # Hold the button 1 s to start training.
        if button_down():
            if press_start is None:
                press_start = time.ticks_ms()
            elif time.ticks_diff(time.ticks_ms(), press_start) > 1000:
                press_start = None
                train_all()
                continue
        else:
            press_start = None

        if PRINT_LAB and time.ticks_diff(time.ticks_ms(), last_print) > 500:
            last_print = time.ticks_ms()
            print("LAB = (%d, %d, %d)  now: %-7s (dist %d)  stable: %s  fps %.0f"
                  % (lab[0], lab[1], lab[2], name, int(d), stable_color()[0], clock.fps()))

        check_uart(lab)


main()
