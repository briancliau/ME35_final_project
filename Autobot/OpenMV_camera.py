# main.py for the OpenMV Cam on the AUTOBOT (fixed-box marble color).
# In the full system the laptop drives, so TAGS_ENABLED = False: the camera only
# reports the marble color to the autobot ESP32 over I2C (register COLOR).
#
# (was: openmv_marble_color.py, fixed-box marble color + AprilTag driving)
# Runs on the OpenMV Cam RT1062. Save it to the camera as main.py to run on power-up.
#
# Two jobs in the same loop, on every frame:
#   1. MARBLE COLOR: looks at a fixed box (ROI) where the marble sits, works out
#      its color (unchanged from before). It can TRAIN itself: see "TRAINING".
#   2. APRILTAG DRIVING: finds AprilTags and works out how the robot should move
#      (steer, throttle), the same way aruco_follow.py did on the laptop.
#
# LINK TO THE ESP32: I2C. The camera is an I2C TARGET (device) at address 0x12
# on P4 = SCL, P5 = SDA. It keeps a small block of "registers" up to date every
# frame; the ESP32 (the I2C controller) reads them 20x a second, and writes a
# command register to start/stop driving or to train. robot_i2c.py and
# marble_eye.py on the ESP32 already know this map.
#
# REGISTER MAP (one byte each; "int8" = -128..127):
#   0  MAGIC     always 0xA5 (lets the ESP32 check the wiring)
#   1  SEQ       +1 every frame. If it stops changing, the camera is stuck or training
#   2  STEER     int8 -100..100, > 0 = turn right
#   3  THROTTLE  int8 -100..100
#   4  STATE     0 idle, 1 turn, 2 forward, 3 reverse, 4 align, 5 done (parked),
#                6 lost (tag not seen), 7 search, 8 paused
#   5  COLOR     stable marble color: 0 unknown, 1 empty, 2 red, 3 green, 4 blue, 5 black, 6 white
#   6  VOTES     how many of the last 9 frames agreed
#   7  L         live LAB in the box: L 0..100
#   8  A         int8
#   9  B         int8
#   10 DIST      overhead: pixels to the parking spot (0..255); onboard: size gap
#   11 BUSY      1 while training (the robot must not drive)
#   12 RESULT    result of the last command: 0 none yet, 1 OK, 2 error
#   13 TAGS      number of AprilTags seen this frame
#   16 CMD       the ESP32 writes a command here; the camera sets it back to 0 when taken:
#                1 GO (drive), 2 STOP (don't drive), 3 TRAIN ALL (guided, ~1 min),
#                4 TRAIN ONE (color code in CMD_ARG, learns what is in the box now)
#   17 CMD_ARG   argument for CMD (write it BEFORE CMD)
#
# TRAINING (three ways to start it, all do the same guided session):
#   1. Set TRAIN_ON_START = True below and press Run in the OpenMV IDE.
#   2. Wire a pushbutton from TRAIN_PIN to GND and hold it for 1 s (any time,
#      or while powering up).
#   3. From the ESP32: write 3 (TRAIN ALL) to register CMD (eye.train() in marble_eye.py).
# The session asks for each color in TRAIN_ORDER. For each one it prints
# "Put RED in the holder... sampling in 10 s" (and blinks the board LED in that
# color), then averages SAMPLE_FRAMES frames. A button press skips the wait.
# The result is saved to colors.json on the camera and loaded at every boot.

import time
import json
import math
import sensor
import image

# =====================================================================
# SETTINGS - everything you may want to change is in this block
# =====================================================================

# ---------- Training ----------
TRAIN_ON_START = False       # True: run guided training as soon as the script starts
TRAIN_ORDER = ("empty", "red", "blue", "green", "black", "white")   # "empty" must be first
TRAIN_WAIT_S = 10            # seconds to swap the marble before each sample
SAMPLE_FRAMES = 20           # frames averaged per color
TRAIN_PIN = None             # e.g. "P0": pushbutton between this pin and GND. None = no button.
                             # GUESS: I don't think the RT1062 has a free user button, so wire one.
COLORS_FILE = "colors.json"  # saved on the camera's flash (or SD card if one is inserted)
PRINT_LAB = True             # print live LAB + guess to the IDE terminal twice a second

# ---------- I2C link to the ESP32 ----------
I2C_ID = 1                   # RT1062: I2C1 is P4 = SCL, P5 = SDA (OpenMV quick reference)
I2C_SCL_PIN = "P4"           # camera pins for the bus; wire P4 -> ESP32 SCL, P5 -> ESP32 SDA
I2C_SDA_PIN = "P5"
I2C_ADDR = 0x12              # must match robot_i2c.py / marble_eye.py

# ---------- Camera ----------
FRAME_SIZE = sensor.QVGA     # 320 x 240
# Box (x, y, w, h) where the marble sits. Keep it SMALLER than the marble so the
# grey ground around it is not inside the box. 30x30 at the bottom middle.
ROI = (250, 180, 30, 30)       # Brian's box (2026-12-07)

# ---------- Colors ----------
# Used only until you train (or if colors.json is missing / broken). GUESSES.
DEFAULT_COLORS = {
    "empty": (63, 38, 13), # light grey ground / empty holder
    "red": (41, 51, 32),
    "green": (32, -26, 13),
    "blue": (36, 40, -75),
    "black": (6, -1, 3),
    "white": (100, -3, 0),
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

# ---------- APRILTAG DRIVING ----------
# Same idea as aruco_follow.py, but the camera does the work and talks I2C.
TAGS_ENABLED = False         # the LAPTOP now drives with ArUco; the camera only checks marble color
TAG_FAMILY = "TAG36H11"       # print tags from this family (the OpenMV default)
# "overhead": camera looks DOWN at the arena and sees two tags, like aruco_follow.py:
#             STATIC_ID stays put, ROBOT_ID is on the robot. Parks the robot beside STATIC_ID.
# "onboard":  camera rides ON the robot looking forward. Drives toward TARGET_ID
#             until the tag looks TARGET_SIZE_PX wide, centred.
TRACK_MODE = "overhead"
DRIVE_ON_START = True         # False: wait for "GO" from the ESP32 before moving
TAG_LOST_GRACE_MS = 200       # keep the last command this long if a tag flickers out
PRINT_TAGS = True             # print tags + drive command to the IDE twice a second
HMIRROR = False               # True if the picture is mirrored (like FLIP_FRAME on the laptop)

# Which way a tag points. The camera reports each tag's rotation; heading is
# HEADING_SIGN * rotation + TAG_HEADING_OFFSET_DEG (0 deg = pointing right on the
# screen, 90 = pointing down). CHECK THIS FIRST: hold a tag with its top pointing
# UP on the screen; PRINT_TAGS must show "hdg -90". Pointing RIGHT must show 0.
# If up/down are swapped, flip HEADING_SIGN; if it is off by 90/180, change the offset.
HEADING_SIGN = -1
TAG_HEADING_OFFSET_DEG = -90

# -- overhead mode (same names and meaning as aruco_follow.py) --
STATIC_ID = 7
ROBOT_ID = 8
TARGET_SIDE = "right"         # park on the "right" or "left" of the static tag
SIDE_DISTANCE_PX = 60         # centre-to-centre distance when parked (QVGA: smaller than on the laptop)
ALIGN_HEADING = True          # finish by turning to face the same way as the static tag
POS_TOL_PX = 10
ANGLE_TOL_DEG = 10
ROBOT_HEADING_OFFSET_DEG = 0  # degrees clockwise (on screen) from the robot tag's top to the robot's front

# -- onboard mode --
TARGET_ID = 7
TARGET_SIZE_PX = 80           # stop when the tag looks this wide (closer = bigger)
SIZE_TOL_PX = 8
CAMERA_HFOV_DEG = 70          # GUESS: horizontal view angle of the lens, to turn pixels into degrees
SEARCH_SPEED = 0              # spin speed while no tag is seen (0 = just stop)

# -- driving (values sent to the robot, -100..100; same as aruco_follow.py) --
DRIVE_SPEED = 45
MIN_DRIVE_SPEED = 30
REVERSE_SPEED = 40
TURN_SPEED = 40
STEER_GAIN = 1.0
STEER_LIMIT = 40
DIST_GAIN = 1.0               # forward speed per pixel (pixels are ~2x smaller than on the laptop)
TURN_ENTER_DEG = 30
TURN_EXIT_DEG = 10
REVERSE_ENABLED = True
REVERSE_MAX_DIST_PX = 50
REVERSE_ENTER_DEG = 30
REVERSE_EXIT_DEG = 50
# =====================================================================

# What the board LED shows while asking for each color (no IDE needed).
LED_HINT = {
    "empty": ("red", "green"),            # yellow
    "red":   ("red",),
    "green": ("green",),
    "blue":  ("blue",),
    "black": ("red", "green", "blue"),    # white
    "white": ("blue", "green"),           # cyan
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
if HMIRROR:
    sensor.set_hmirror(True)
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
        for name in DEFAULT_COLORS:          # e.g. "white" added after the file was saved
            if name not in c:
                c[name] = DEFAULT_COLORS[name]
                print("No trained", name, "- using the guess", c[name], "(train it!)")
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
# AprilTags -> how the robot should move (port of aruco_follow.py's Follower)
# Image coordinates: x right, y DOWN, so angles grow clockwise on screen.
# ---------------------------------------------------------------------
def wrap(a):
    """Angle in radians to -pi..pi."""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Tag:
    def __init__(self, t):
        self.id = _v(t.id)
        self.cx = _v(t.cx)
        self.cy = _v(t.cy)
        self.w = _v(t.w)
        self.h = _v(t.h)
        self.rect = _v(t.rect)
        rot = _v(t.rotation)                                   # radians
        self.heading = wrap(HEADING_SIGN * rot + math.radians(TAG_HEADING_OFFSET_DEG))
        # unit vector pointing to the tag's right side (heading + 90 deg, clockwise on screen)
        self.rx = math.cos(self.heading + math.pi / 2)
        self.ry = math.sin(self.heading + math.pi / 2)


def _tag_family():
    try:
        return getattr(image, TAG_FAMILY)
    except Exception:
        return None


_FAMILY = None


def find_tags(img):
    """{id: Tag} for every tag in view."""
    global _FAMILY
    if _FAMILY is None:
        _FAMILY = _tag_family()
    try:
        if _FAMILY is not None:
            found = img.find_apriltags(families=_FAMILY)
        else:
            found = img.find_apriltags()
    except Exception as e:
        print("find_apriltags:", e)
        return {}
    out = {}
    for t in found:
        tag = Tag(t)
        out[tag.id] = tag
    return out


class Follower:
    """Overhead mode: park the robot tag beside the static tag (same as aruco_follow.py)."""

    def __init__(self):
        self.mode = "idle"      # idle | turn | forward | reverse | align | done
        self.target = None
        self.dist = 0.0

    def reset(self):
        self.mode = "idle"

    def update(self, robot, static):
        side = 1.0 if TARGET_SIDE == "right" else -1.0
        tx = static.cx + side * SIDE_DISTANCE_PX * static.rx
        ty = static.cy + side * SIDE_DISTANCE_PX * static.ry
        self.target = (tx, ty)

        robot_heading = robot.heading + math.radians(ROBOT_HEADING_OFFSET_DEG)
        dx, dy = tx - robot.cx, ty - robot.cy
        dist = (dx * dx + dy * dy) ** 0.5
        self.dist = dist

        settled = self.mode in ("align", "done")
        pos_tol = POS_TOL_PX * (1.5 if settled else 1.0)

        # ---- close enough: final heading alignment ----
        if dist <= pos_tol:
            if not ALIGN_HEADING:
                self.mode = "done"
                return 0, 0
            err_deg = math.degrees(wrap(static.heading - robot_heading))
            tol = ANGLE_TOL_DEG * (2.0 if self.mode == "done" else 1.0)
            if abs(err_deg) <= tol:
                self.mode = "done"
                return 0, 0
            self.mode = "align"
            return (TURN_SPEED if err_deg > 0 else -TURN_SPEED), 0

        # ---- still far: go to the parking spot ----
        bearing = math.atan2(dy, dx)
        err_deg = math.degrees(wrap(bearing - robot_heading))                 # >0: target is to the right
        back_err_deg = math.degrees(wrap(bearing - robot_heading - math.pi))  # error if driving backwards

        if self.mode == "reverse" and dist < REVERSE_MAX_DIST_PX and abs(back_err_deg) < REVERSE_EXIT_DEG:
            pass
        elif REVERSE_ENABLED and dist < REVERSE_MAX_DIST_PX and abs(back_err_deg) < REVERSE_ENTER_DEG:
            self.mode = "reverse"
        elif self.mode == "turn" and abs(err_deg) > TURN_EXIT_DEG:
            pass
        elif abs(err_deg) > TURN_ENTER_DEG:
            self.mode = "turn"
        else:
            self.mode = "forward"

        if self.mode == "reverse":
            steer = clamp(STEER_GAIN * back_err_deg, -STEER_LIMIT, STEER_LIMIT)
            return steer, -REVERSE_SPEED
        if self.mode == "turn":
            return (TURN_SPEED if err_deg > 0 else -TURN_SPEED), 0
        steer = clamp(STEER_GAIN * err_deg, -STEER_LIMIT, STEER_LIMIT)
        throttle = clamp(DIST_GAIN * dist, MIN_DRIVE_SPEED, DRIVE_SPEED)
        return steer, throttle


class Approacher:
    """Onboard mode: drive toward TARGET_ID until it looks TARGET_SIZE_PX wide."""

    def __init__(self):
        self.mode = "idle"
        self.target = None
        self.dist = 0.0

    def reset(self):
        self.mode = "idle"

    def update(self, tag, img_w):
        self.target = (tag.cx, tag.cy)
        err_deg = (tag.cx - img_w / 2) * CAMERA_HFOV_DEG / img_w        # >0: tag is to the right
        size = max(tag.w, tag.h)
        gap = TARGET_SIZE_PX - size                                     # >0: still too far
        self.dist = gap
        settled = self.mode == "done"
        if abs(gap) <= SIZE_TOL_PX * (1.5 if settled else 1.0) and abs(err_deg) <= ANGLE_TOL_DEG:
            self.mode = "done"
            return 0, 0
        if (self.mode == "turn" and abs(err_deg) > TURN_EXIT_DEG) or abs(err_deg) > TURN_ENTER_DEG:
            self.mode = "turn"
            return (TURN_SPEED if err_deg > 0 else -TURN_SPEED), 0
        steer = clamp(STEER_GAIN * err_deg, -STEER_LIMIT, STEER_LIMIT)
        if gap < -SIZE_TOL_PX:                                          # too close: back up
            self.mode = "reverse"
            return steer, -REVERSE_SPEED
        if abs(gap) <= SIZE_TOL_PX:                                     # right distance: just turn to centre
            self.mode = "align"
            return (TURN_SPEED if err_deg > 0 else -TURN_SPEED), 0
        self.mode = "forward"
        return steer, clamp(DIST_GAIN * gap, MIN_DRIVE_SPEED, DRIVE_SPEED)


class Driver:
    """Runs the tag tracking every frame and keeps the current drive command."""

    def __init__(self):
        self.running = DRIVE_ON_START
        self.cmd = (0, 0)
        self.state = "idle"
        self.last_seen = time.ticks_ms()
        self.tags = {}
        self.ctl = Follower() if TRACK_MODE == "overhead" else Approacher()

    def update(self, img):
        self.tags = find_tags(img)
        now = time.ticks_ms()
        if TRACK_MODE == "overhead":
            robot, static = self.tags.get(ROBOT_ID), self.tags.get(STATIC_ID)
            seen = robot is not None and static is not None
        else:
            tag = self.tags.get(TARGET_ID)
            seen = tag is not None

        if not self.running:
            self.cmd = (0, 0)
            self.ctl.reset()
            self.state = "paused"
        elif seen:
            self.last_seen = now
            if TRACK_MODE == "overhead":
                self.cmd = self.ctl.update(robot, static)
            else:
                self.cmd = self.ctl.update(tag, _v(img.width))
            self.state = self.ctl.mode
        elif time.ticks_diff(now, self.last_seen) > TAG_LOST_GRACE_MS:
            self.ctl.reset()
            if TRACK_MODE == "onboard" and SEARCH_SPEED:
                self.cmd = (SEARCH_SPEED, 0)                            # spin to look for the tag
                self.state = "search"
            else:
                self.cmd = (0, 0)                                       # lost a tag: stop
                self.state = "lost"
        # else: a tag flickered out for a moment - keep the previous command
        self.cmd = (int(self.cmd[0]), int(self.cmd[1]))

    def draw(self, img):
        for t in self.tags.values():
            try:
                img.draw_rectangle(t.rect, color=(255, 0, 0))
                tip = (int(t.cx + 25 * math.cos(t.heading)), int(t.cy + 25 * math.sin(t.heading)))
                img.draw_line((t.cx, t.cy, tip[0], tip[1]), color=(0, 255, 0))
                img.draw_string(t.cx + 4, t.cy + 4, str(t.id), color=(255, 255, 0))
            except Exception:
                pass
        if self.ctl.target is not None:
            try:
                img.draw_circle((int(self.ctl.target[0]), int(self.ctl.target[1]), POS_TOL_PX),
                                color=(0, 0, 255))
            except Exception:
                pass

    def describe(self):
        parts = []
        for i in sorted(self.tags):
            t = self.tags[i]
            parts.append("id %d (%d,%d) hdg %d" % (i, t.cx, t.cy, int(math.degrees(t.heading))))
        return "tags: %s | mode %s | steer %+d throttle %+d" % (
            ", ".join(parts) if parts else "none", self.state, self.cmd[0], self.cmd[1])


driver = Driver()


# ---------------------------------------------------------------------
# I2C target: registers the ESP32 reads / writes (map at the top of the file)
# ---------------------------------------------------------------------
from machine import I2CTarget

R_MAGIC, R_SEQ, R_STEER, R_THROTTLE, R_STATE = 0, 1, 2, 3, 4
R_COLOR, R_VOTES, R_L, R_A, R_B, R_DIST = 5, 6, 7, 8, 9, 10
R_BUSY, R_RESULT, R_TAGS = 11, 12, 13
R_CMD, R_CMD_ARG = 16, 17
CMD_GO, CMD_STOP, CMD_TRAIN_ALL, CMD_TRAIN_ONE = 1, 2, 3, 4

STATES = ("idle", "turn", "forward", "reverse", "align", "done", "lost", "search", "paused")
COLOR_CODES = ("unknown", "empty", "red", "green", "blue", "black", "white")   # same as marble_eye.py

regs = bytearray(32)
regs[R_MAGIC] = 0xA5
i2c_target = None


def start_i2c():
    """Start the I2C target. Your firmware uses I2C1's fixed pins (P4 = SCL, P5 = SDA),
    so try that first; only older firmware needs the pins named."""
    global i2c_target
    try:
        i2c_target = I2CTarget(I2C_ID, addr=I2C_ADDR, mem=regs)
        print("I2C target ready: bus %d (P4 = SCL, P5 = SDA), address 0x%02X" % (I2C_ID, I2C_ADDR))
        return
    except Exception as e:
        first = e
    try:
        from machine import Pin
        i2c_target = I2CTarget(I2C_ID, addr=I2C_ADDR, mem=regs,
                               scl=Pin(I2C_SCL_PIN), sda=Pin(I2C_SDA_PIN))
        print("I2C target ready: bus %d, address 0x%02X, SCL = %s, SDA = %s"
              % (I2C_ID, I2C_ADDR, I2C_SCL_PIN, I2C_SDA_PIN))
    except Exception as e:
        print("I2C target failed to start:", first, "/", e)
        print("Update the OpenMV firmware (Tools > Install the latest release firmware).")


def _u8(v):
    return int(v) & 0xFF                    # int8 values are stored as two's complement


_seq = 0


def publish(lab, busy=False):
    """Copy the latest results into the registers. SEQ goes last."""
    global _seq
    steer, throttle = driver.cmd if (TAGS_ENABLED and not busy) else (0, 0)
    regs[R_STEER] = _u8(steer)
    regs[R_THROTTLE] = _u8(throttle)
    state = "paused" if busy else (driver.state if TAGS_ENABLED else "idle")
    regs[R_STATE] = STATES.index(state) if state in STATES else 0
    name, votes = stable_color()
    regs[R_COLOR] = COLOR_CODES.index(name) if name in COLOR_CODES else 0
    regs[R_VOTES] = _u8(votes)
    regs[R_L] = _u8(max(0, min(100, lab[0])))
    regs[R_A] = _u8(max(-128, min(127, lab[1])))
    regs[R_B] = _u8(max(-128, min(127, lab[2])))
    regs[R_DIST] = _u8(max(0, min(255, abs(driver.ctl.dist))))
    regs[R_BUSY] = 1 if busy else 0
    regs[R_TAGS] = _u8(min(255, len(driver.tags)))
    _seq = (_seq + 1) & 0xFF
    regs[R_SEQ] = _seq


def stop_for_training(lab):
    publish(lab, busy=True)                 # tell the robot to stop before the long job


def check_command(lab):
    """Do the command the ESP32 wrote into R_CMD, if any."""
    cmd = regs[R_CMD]
    if not cmd:
        return
    arg = regs[R_CMD_ARG]
    regs[R_CMD] = 0                          # taken
    ok = True
    try:
        if cmd == CMD_GO:
            driver.running = True
            print("I2C: GO")
        elif cmd == CMD_STOP:
            driver.running = False
            driver.cmd = (0, 0)
            print("I2C: STOP")
        elif cmd == CMD_TRAIN_ALL:
            print("I2C: TRAIN ALL")
            stop_for_training(lab)
            train_all()
        elif cmd == CMD_TRAIN_ONE:
            name = COLOR_CODES[arg] if 0 < arg < len(COLOR_CODES) else None
            if name is None:
                raise ValueError("bad color code %d" % arg)
            print("I2C: TRAIN", name)
            stop_for_training(lab)
            train_one(name)
            history[:] = []
        else:
            raise ValueError("unknown command %d" % cmd)
    except Exception as e:
        print("I2C command failed:", e)
        ok = False
    regs[R_RESULT] = 1 if ok else 2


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
    if TAGS_ENABLED:
        print("AprilTag driving:", TRACK_MODE, "mode,", "driving" if driver.running else "waiting for GO")
    start_i2c()
    last_print = time.ticks_ms()
    last_state = None
    press_start = None
    while True:
        clock.tick()
        img = sensor.snapshot()
        lab = measure(img)                           # color first, before anything is drawn
        name, d = classify(lab)
        add_vote(name)
        if TAGS_ENABLED:
            driver.update(img)

        # Hold the button 1 s to start training.
        if button_down():
            if press_start is None:
                press_start = time.ticks_ms()
            elif time.ticks_diff(time.ticks_ms(), press_start) > 1000:
                press_start = None
                stop_for_training(lab)
                train_all()
                continue
        else:
            press_start = None

        now = time.ticks_ms()
        publish(lab)                                 # registers the ESP32 reads
        if TAGS_ENABLED and driver.state != last_state:
            last_state = driver.state
            print("drive mode:", driver.state)

        img.draw_rectangle(ROI, color=(0, 255, 0))   # shows the ROI in the IDE
        if TAGS_ENABLED:
            driver.draw(img)

        if time.ticks_diff(now, last_print) > 500:
            last_print = now
            if PRINT_LAB:
                print("LAB = (%d, %d, %d)  now: %-7s (dist %d)  stable: %s  fps %.0f"
                      % (lab[0], lab[1], lab[2], name, int(d), stable_color()[0], clock.fps()))
            if TAGS_ENABLED and PRINT_TAGS:
                print("   " + driver.describe())

        check_command(lab)


main()
