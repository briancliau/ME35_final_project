"""
mission_control.py - runs on the LAPTOP (regular Python 3.9+, not MicroPython).

    pip install opencv-python bleak numpy pillow
    python mission_control.py goal.jpg                 (zone colors come over MQTT to the autobot)
    python mission_control.py goal.jpg --zones rwg     (or type them here: zone A red, B white, C green)

1. Reads goal.jpg (marble_colors.py) and prints the LOAD ORDER on the terminal:
   column 1 top to bottom, then column 2, then column 3 (empty cells skipped).
2. Bluetooth to the AUTOBOT: sends that order ("L rkbgrkbgr"). Load the marbles in that
   order, then press g: the autobot pre-spins its dispenser and answers "READY".
3. Tracks the ArUco markers with the overhead camera and drives the autobot to each stop of
   ROUTE (drawing lanes in load order, then zones A, B, C, then HOME).
4. At each stop it says "A <place>" and WAITS. The autobot checks the marble:
     right color -> dispenses, says "OK <place>" -> the laptop drives to the next stop;
     wrong color -> says "T R": the laptop turns it REJECT_TURN_DEG (90) to the right,
                    checked with the camera, and says "T OK"; the autobot throws the marble
                    out; "T B": the laptop turns it back to the parked spot and heading,
                    says "T OK"; the autobot checks the next marble.
     out of marbles -> "N": the laptop drives it to the Loading Dock, you reload and press g,
                    then it goes back to the same stop.
5. At HOME the autobot says "D": the laptop saves the overhead picture as drawing.jpg.

Markers (DICT_4X4_50), arena layout of 2026-12-10:
    5 START / loading dock (green box)      4 drawing corner with the chutes (purple box)
    2 zone A (top left)                     1 zone B (middle box)      3 zone C
    8 on the autobot (top of marker 8 = robot front)
Route after g: 5 -> 4 (draw) -> zone A (top left) -> zone B (1) -> zone C (3) -> back to 5.

Keys (click the video window first):
    q quit   space pause/resume   g GO (marbles loaded)   a "arrived" by hand
    t "turn done" by hand   n skip to the next stop   p save drawing.jpg now
Mouse: LEFT-CLICK = set the parking spot of the CURRENT stop there (prints the PLACES line).
"""

import argparse
import asyncio
import json
import os
import math
import queue
import struct
import sys
import threading
import time

import cv2
import numpy as np
from bleak import BleakClient, BleakScanner

import marble_colors

# =====================================================================
# SETTINGS
# =====================================================================
# ---------- Order ----------
ZONES_FIRST = False          # False: draw first, then zones A, B, C (the drawing marbles are
                             # loaded first, so they come out first). True: zones first
                             # (then load the zone spares BEFORE the drawing marbles).
SPARES_PER_COLOR = 1         # spares to suggest per color for the zones (colors come later by MQTT)
SPARE_COLORS = ("red", "green", "blue", "black", "white")

# ---------- BLE (must match autobot/main.py and rc_car/main.py) ----------
AUTOBOT_NAME = "AUTOBOT"
AUTOBOT_DRIVE_UUID = "6e0a0202-0000-4c0e-9c52-0d1c5a7a0001"
AUTOBOT_CMD_UUID = "6e0a0203-0000-4c0e-9c52-0d1c5a7a0001"
AUTOBOT_STATUS_UUID = "6e0a0204-0000-4c0e-9c52-0d1c5a7a0001"
RCCAR_ENABLED = False        # True only if the RC car runs with LAPTOP_LIST = True
RCCAR_NAME = "RC-CAR"
RCCAR_CMD_UUID = "6e0a0302-0000-4c0e-9c52-0d1c5a7a0001"
SEND_HZ = 20
SCAN_TIMEOUT_S = 5.0
RECONNECT_DELAY_S = 1.0

# ---------- Camera / markers (working values from aruco_follow.py, 2026-12-07) ----------
CAMERA_INDEX = 0             # default camera. Different laptop? Don't edit this: start with
                             # --camera N (Yeongkyu's laptop: --camera 2)
# Sharper picture so the small drawing-corner marker (4) is found. The camera may refuse a
# size: the real size is printed at start. If the video gets slow, try 1280 x 720.
CAMERA_WIDTH = 1920
CAMERA_HEIGHT = 1080
CAMERA_MJPG = True           # most USB webcams only give full HD at a good frame rate in MJPG
CAMERA_AUTOFOCUS = True      # False + CAMERA_FOCUS to lock focus (0..255 on most webcams)
CAMERA_FOCUS = None          # e.g. 0 (far away). None = leave it
CAMERA_SHARPNESS = None      # e.g. 200. None = leave it
DETECT_SHARPEN = True        # sharpen + boost contrast of the gray image before looking for markers
DETECT_UPSCALE = 1.0         # 1.5 or 2.0 helps tiny markers (slower); corners are scaled back
SHOW_WIDTH = 1280            # the window is shrunk to this width (clicks are scaled back)
FLIP_FRAME = True            # KEEP True: this camera image comes in mirrored
ROBOT_ID = 8
MARKER_LOST_GRACE_S = 0.2
ARRIVE_HOLD_S = 0.5          # must stay parked this long before telling the autobot
PHOTO_FILE = "drawing.jpg"   # saved from the overhead camera when the autobot says "D"

# Where to park for each place: (marker id, forward_px, right_px) in that marker's OWN frame
# (forward = where the printed marker's top points). Same as TARGETS in aruco_follow.py.
# Left-click the video during a stop to set it; the line to paste is printed.
# New arena layout (2026-12-10). Offsets are GUESSES: click the red circle into place.
PLACES = {
    "LOAD":   (5, -95, 0),       # start / loading dock, green box (marker 5)
    "HOME":   (5, -95, 0),       # back to the start at the end (photo)
    "DRAW 1": (4, -190, -40),     # drawing chutes, purple box (marker 4): three lanes
    "DRAW 2": (4, -190, 0),
    "DRAW 3": (4, -210, 40),
    "ZONE A": (2, -95, 0),       # top left (marker 2: change the id if that box has another)
    "ZONE B": (1, -95, 0),       # middle box (marker 1)
    "ZONE C": (3, -95, 0),       # marker 3
    # Waypoints: (tag id, forward_px, right_px) like the stops, e.g. (6, 0, 0) = right over
    # tag 6. Or (-1, screen x, screen y) = a fixed point on the screen ((-1, 0, 0) = not set).
    # Fine-tune with: python drive_test.py --setup "VIA A" (place the robot, press s)
    "VIA A":  (6, 0, 0),         # tag 6: right of zone B, left of + below the drawing zone
}
PLACES_FILE = "places.json"  # clicked spots are saved here and loaded at every start
                             # (they win over the numbers above; delete the file to go back)
ONE_DRAW_SPOT = True         # False = a separate spot per column (DRAW 1/2/3, straight-in approach).
                             # True = park ONCE at "DRAW 2" (middle column) for every drawing marble, then
                             # TURN in place a few degrees to aim at the left / right column (below).
                             # (chutes.USE_IN_MISSION must be False on the autobot: the laptop aims.)

# ---------- Aiming at the drawing columns by turning (ONE_DRAW_SPOT) ----------
# Park at "DRAW 2" (set it with --setup far enough back that the robot can turn without hitting
# the box), then tilt left / right by AIM_DEG for the outer columns.
AIM_DEG = 0                  # 0 = the laptop does NOT tilt: the autobot does it (chutes.py, wheel
                             # encoders). Only set this if chutes.USE_IN_MISSION = False.
                             # None = work it out from EXIT_ARM_MM and COLUMN_GAP_MM below:
# turning by an angle swings the dispenser exit sideways by EXIT_ARM_MM * sin(angle)
EXIT_ARM_MM = 120            # MEASURE: from the point midway between the two wheels to where the
                             # marble leaves the robot, along the robot's forward direction
                             # (negative if the exit is BEHIND the wheels)
COLUMN_GAP_MM = 20           # center-to-center distance between neighbouring column entrances
AIM_DIR = {"DRAW 1": -1, "DRAW 2": 0, "DRAW 3": 1}   # -1 = the column LEFT of the middle one on
                             # screen (or above it, if the box faces sideways), +1 = right/below
AIM_TOL_DEG = 2.0            # aim accuracy (2 deg * 120 mm = ~4 mm at the exit)
AIM_PULSE_S = 0.05           # aiming turns are small: short nudges with a pause after each
                             # (raise to 0.07 if a nudge doesn't move the robot at all)
AIM_TRIM_DEG = {"DRAW 1": 0.0, "DRAW 2": 0.0, "DRAW 3": 0.0}   # fine-tune each column after a test drop
ALIGN_HEADING = True         # finish each stop facing the same way as the marker
SNAP_HEADING = True          # ...rounded to the nearest screen axis (0/90/180/270 deg), so the
                             # robot sits square with the zones / columns even if a tag is
                             # taped down a bit crooked. False = the tag's exact angle.
PLACE_TOL_PX = {"HOME": 80, "LOAD": 80}     # bigger "arrived" circle for these stops
PLACE_ANGLE_TOL_DEG = {"HOME": 45, "LOAD": 45}   # ...and a looser heading (photo / reload only)
POS_TOL_PX = 30               # "arrived" circle radius (40 -> 25 on 2026-12-11: parks more precisely)
ANGLE_TOL_DEG = 5             # heading must be this square at a zone (10 -> 5 on 2026-12-11: parked crooked)

# ---------- Straight lines (no diagonals) ----------
# Which way to drive in an L. "xy" = across (x) first, then the final approach up/down (y):
# the robot ends up moving along the columns. "yx" = up/down (y) first to the zone's row,
# then straight across (x) into it. Stops not listed drive straight (diagonal) to the spot.
LEG_ORDER = {"DRAW": "xy", "ZONE": "yx"}
STRAIGHT_PLACES = tuple(LEG_ORDER)  # (kept for older code that reads it)
LEG_TOL_PX = 50              # the first leg is done when the robot is this close on that axis

# ---------- Waypoints (go AROUND things) ----------
# Drive through these points, in order, on the way TO a stop / when LEAVING a stop.
# Zone A: the drawing zone is straight above HOME, so going straight up would cross it.
VIA_TO = {"ZONE A": ["VIA A"]}
VIA_FROM = {"ZONE A": ["VIA A"]}
VIA_ORDER = "xy"             # how to reach a waypoint: "xy" across first, then up/down;
                             # "yx" the other way; "" straight at it
# ---------- Precise straight-in approach (the drawing columns are only ~20 mm apart) ----------
# Line up ROUGHLY a way out (STANDOFF_PX), square up, then drive in slowly, steering gently
# onto the column's line, so the small sideways error shrinks on the way in (like parallel
# parking). A 2-wheel robot can't slide sideways, so it never tries to fix a few mm by turning.
# If it arrives more than APPROACH_X_TOL_PX off, it backs straight out and drives in again.
APPROACH_PLACES = ("DRAW",)
STANDOFF_PX = 200            # line up this far out from the spot (~2 ft: room to correct)
STAGE_TOL_PX = 45            # line-up only has to be this close sideways (rough)
APPROACH_X_TOL_PX = 8        # sideways error allowed AT the box (~1/3 of the 20 mm column gap)
APPROACH_ABORT_PX = 50       # this far off on the way in: back out now, don't wait for the end
APPROACH_RETRIES = 1         # back out and drive in again at most this many times, then accept
SQUARE_TOL_DEG = 4           # how square it must face the box before going in
FINAL_SQUARE_TOL_DEG = 3     # ...and again after driving in (the tilt to columns 1 / 3 is counted
                             # from this heading, so crooked here = every outer marble off)
SQUARE_TIMEOUT_S = 10        # still not square after this long: accept it and carry on
                             # (never hunt left/right for minutes)
CREEP_SPEED = 40             # driving in (slow, steady); raise if it stalls
CREEP_STEER = 10             # max steering while driving in (small = straight)
CREEP_GAIN = 0.6
CREEP_LOOKAHEAD_PX = 150     # steers toward the line this far ahead (bigger = gentler, less swing)
CREEP_I_GAIN = 0.4           # slowly builds up extra steering to cancel a robot that pulls to
CREEP_I_MAX = 6              # ...one side (one motor stronger). 0 = off
SIDE_SMOOTH = 0.3            # smoothing of the sideways reading (camera jitter): 1 = none
CREEP_FINAL_PX = 60          # last stretch of the drive-in: slow down and steer to FACE THE BOX
CREEP_FINAL_SPEED = 32       # ...instead of toward the line, so it arrives slow and square
                             # (the autobot keeps a moving wheel going at 32 %; kick-start in main.py)
CREEP_STOP_EARLY_PX = 4      # cut the motors this much before the spot (it coasts a little)

VIA_TOL_PX = 90              # "passed the waypoint" when this close (a waypoint needn't be exact)
CIRCLE_MAX_DEG = 540         # turned this much without getting 30 px closer = going in circles:
                             # skip the waypoint (or back up + retry when driving to a stop)
ROBOT_HEADING_OFFSET_DEG = 0

# ---------- Reject turn (wrong marble) ----------
REJECT_TURN_DEG = 90         # aim: turn right about this much before the wrong marble is dispensed
REJECT_MIN_DEG = 70          # ...but anything from 70 to 110 deg right counts as turned:
REJECT_MAX_DEG = 110         # it stops there, throws the marble out, then re-parks on the marker
REJECT_SLACK_DEG = 5         # once stopped, a little coasting past the window is still OK
TURN_HOLD_S = 0.4            # must stay inside the window this long

# ---------- Driving (same as aruco_follow.py) ----------
DRIVE_SPEED = 48
MIN_DRIVE_SPEED = 40         # left wheel sticks below ~35%: keep every speed >= 40
REVERSE_SPEED = 45

# ---------- Backing out ----------
BACKUP_PX = 95               # "about a foot" in camera pixels (140 backed up ~1.5 ft on 2026-12-11)
BACKUP_SPEED = 45
BACKUP_TIMEOUT_S = 3.0       # give up backing after this long (stuck against something)
SWAY_MAX = 6                 # this many left<->right or forward<->back swings near the circle
SWAY_ZONE_PX = 200           # ...within this distance of the spot (~1.5 ft) = stuck: back up, retry
BACK_OUT_FROM = ("ZONE", "DRAW")   # leaving a stop whose name starts with one of these...
BACK_OUT_TO = ("HOME", "LOAD")   # ...for one of these: back up BACKUP_PX first, so it doesn't
                                 # turn on top of the zone. BACK_OUT_TO = () = before ANY next stop
TURN_SPEED = 45              # fastest spin (far from the goal heading)
TURN_MIN_SPEED = 30          # gentle small turns (the autobot kick-starts a sticky wheel, main.py)
TURN_GAIN = 0.7              # spin speed per degree of error: slows down as it gets close
TURN_SETTLE_S = 0.35         # within ~2x the tolerance: stop this long, then look again (camera lag)
PRINT_FPS = True             # print camera frames/second every 2 s (slow video = more overshoot)
STEER_GAIN = 1.0
STEER_LIMIT = 40
DIST_GAIN = 0.5
TURN_ENTER_DEG = 30
TURN_EXIT_DEG = 10
REVERSE_ENABLED = True
REVERSE_MAX_DIST_PX = 120
REVERSE_ENTER_DEG = 30
REVERSE_EXIT_DEG = 50
# =====================================================================

CODE = {"red": "r", "green": "g", "blue": "b", "black": "k", "white": "w"}
NAME = {v: k for k, v in CODE.items()}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------------
# Goal picture -> load order and route
# ---------------------------------------------------------------------
def make_plan(path):
    """Returns (load list [(color, row, col)], route [place, ...])."""
    grid = marble_colors.read_goal(path)              # grid[row][col] = (name, rgb)
    order = marble_colors.load_order(grid)            # column 1 top->bottom, column 2, column 3
    print("")
    print("Goal picture:")
    for r in range(3):
        print("   " + "  ".join("%-6s" % grid[r][c][0] for c in range(3)))

    draw_stops = ["DRAW %d" % col for _, _, col in order]
    zone_stops = ["ZONE A", "ZONE B", "ZONE C"]
    route = (zone_stops + draw_stops if ZONES_FIRST else draw_stops + zone_stops) + ["HOME"]

    spares = [c for c in SPARE_COLORS for _ in range(SPARES_PER_COLOR)]
    print("")
    print("=" * 52)
    print(" LOAD THE AUTOBOT IN THIS ORDER (first in = first out)")
    print("=" * 52)
    n = 0
    if ZONES_FIRST:
        print(" zone spares (colors come by MQTT):  " + ", ".join(spares))
        n = len(spares)
    for name, r, c in order:
        n += 1
        print("  %2d. %-6s  -> drawing column %d, row %d" % (n, name.upper(), c, r))
    if not ZONES_FIRST:
        print(" then zone spares (colors come by MQTT): " + ", ".join(spares))
    print(" order sent to autobot: L " + "".join(CODE.get(nm, "?") for nm, _, _ in order))
    print("=" * 52)
    print(" route: " + " -> ".join(route))
    print(" Load the marbles, then press g in the video window.")
    print("")
    return order, route


# ---------------------------------------------------------------------
# Bluetooth: both robots in one asyncio loop in a background thread
# ---------------------------------------------------------------------
class Radio(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self._lock = threading.Lock()
        self._drive = (0, 0)
        self.auto_out = queue.Queue()     # text to the autobot
        self.auto_in = queue.Queue()      # text from the autobot
        self.rc_text = None               # latest text for the RC car
        self._rc_sent = None
        self.auto_connected = False
        self.rc_connected = False
        self._stop = threading.Event()

    def drive(self, steer, throttle):
        with self._lock:
            self._drive = (int(clamp(steer, -100, 100)), int(clamp(throttle, -100, 100)))

    def send(self, text):
        print("laptop >>", text)
        self.auto_out.put(text)

    def stop(self):
        self.drive(0, 0)
        time.sleep(0.2)
        self._stop.set()

    def run(self):
        asyncio.run(self._main())

    async def _main(self):
        if RCCAR_ENABLED:
            await asyncio.gather(self._autobot(), self._rccar())
        else:
            await self._autobot()

    async def _find(self, name):
        print("Scanning for", name)
        return await BleakScanner.find_device_by_name(name, timeout=SCAN_TIMEOUT_S)

    async def _autobot(self):
        while not self._stop.is_set():
            try:
                dev = await self._find(AUTOBOT_NAME)
                if dev is None:
                    await asyncio.sleep(RECONNECT_DELAY_S)
                    continue

                def on_drop(_):
                    print("Autobot link lost (out of range, autobot reset, or radio busy)")

                async with BleakClient(dev, disconnected_callback=on_drop, timeout=15.0) as client:
                    print("Connected to", AUTOBOT_NAME)

                    def on_status(_, data):
                        self.auto_in.put(bytes(data).decode(errors="ignore").strip())

                    await client.start_notify(AUTOBOT_STATUS_UUID, on_status)
                    self.auto_connected = True
                    last_sent, last_t = None, 0.0
                    while client.is_connected and not self._stop.is_set():
                        while not self.auto_out.empty():
                            text = self.auto_out.get()
                            await client.write_gatt_char(AUTOBOT_CMD_UUID, text.encode(), response=True)
                        with self._lock:
                            steer, throttle = self._drive
                        if (steer, throttle) != last_sent or time.time() - last_t > 0.2:
                            await client.write_gatt_char(AUTOBOT_DRIVE_UUID,
                                                         struct.pack("<bb", steer, throttle), response=False)
                            last_sent, last_t = (steer, throttle), time.time()
                        await asyncio.sleep(1.0 / SEND_HZ)
                    try:
                        await client.write_gatt_char(AUTOBOT_DRIVE_UUID, b"\x00\x00", response=False)
                    except Exception:
                        pass
            except Exception as e:
                print("Autobot BLE error:", e)
            finally:
                if self.auto_connected:
                    print("Autobot disconnected")
                self.auto_connected = False
            await asyncio.sleep(RECONNECT_DELAY_S)

    async def _rccar(self):
        while not self._stop.is_set():
            try:
                dev = await self._find(RCCAR_NAME)
                if dev is None:
                    await asyncio.sleep(RECONNECT_DELAY_S)
                    continue
                async with BleakClient(dev) as client:
                    print("Connected to", RCCAR_NAME)
                    self.rc_connected = True
                    self._rc_sent = None
                    while client.is_connected and not self._stop.is_set():
                        text = self.rc_text
                        if text and text != self._rc_sent:
                            await client.write_gatt_char(RCCAR_CMD_UUID, text.encode(), response=True)
                            self._rc_sent = text
                        await asyncio.sleep(0.2)
            except Exception as e:
                print("RC car BLE error:", e)
            finally:
                if self.rc_connected:
                    print("RC car disconnected")
                self.rc_connected = False
            await asyncio.sleep(RECONNECT_DELAY_S)


# ---------------------------------------------------------------------
# Markers and driving (aruco_follow.py)
# ---------------------------------------------------------------------
class Marker:
    def __init__(self, corners):
        c = np.asarray(corners, dtype=float).reshape(4, 2)
        self.center = c.mean(axis=0)
        up = (c[0] - c[3]) + (c[1] - c[2])
        right = (c[1] - c[0]) + (c[2] - c[3])
        self.heading = math.atan2(up[1], up[0])
        self.up = up / (np.linalg.norm(up) + 1e-9)
        self.right = right / (np.linalg.norm(right) + 1e-9)


def load_places():
    if not os.path.exists(PLACES_FILE):
        load_aim()
        return
    try:
        with open(PLACES_FILE) as f:
            saved = json.load(f)
        used = {}
        for name, v in saved.items():
            v = tuple(int(x) for x in v)
            if name in PLACES and PLACES[name][0] != v[0]:
                # clicked for the OLD layout (other marker): ignore it, click it again
                print("Ignoring old spot for %s (marker %d, now marker %d): click it again"
                      % (name, v[0], PLACES[name][0]))
                continue
            PLACES[name] = v
            used[name] = v
        print("Parking spots loaded from", PLACES_FILE, ":", used)
    except Exception as e:
        print("Could not read", PLACES_FILE, ":", e)
    load_aim()


AIM_FILE = "aim.json"        # tilt angles saved by tilt_cal.py (win over AIM_DEG / AIM_TRIM_DEG)


def load_aim():
    global AIM_DEG
    if not os.path.exists(AIM_FILE):
        return
    try:
        with open(AIM_FILE) as f:
            saved = json.load(f)
        if "AIM_DEG" in saved:
            AIM_DEG = saved["AIM_DEG"]
        AIM_TRIM_DEG.update(saved.get("AIM_TRIM_DEG", {}))
        print("Tilt loaded from %s: AIM_DEG %s, trims %s" % (AIM_FILE, AIM_DEG, AIM_TRIM_DEG))
    except Exception as e:
        print("Could not read", AIM_FILE, ":", e)


def save_aim():
    with open(AIM_FILE, "w") as f:
        json.dump({"AIM_DEG": AIM_DEG, "AIM_TRIM_DEG": AIM_TRIM_DEG}, f, indent=1)


def save_place(name):
    saved = {}
    if os.path.exists(PLACES_FILE):
        try:
            with open(PLACES_FILE) as f:
                saved = json.load(f)
        except Exception:
            saved = {}
    saved[name] = list(PLACES[name])
    with open(PLACES_FILE, "w") as f:
        json.dump(saved, f, indent=1)


def spot_of(place):
    name = "DRAW 2" if (ONE_DRAW_SPOT and place.startswith("DRAW")) else place
    return name, PLACES.get(name)


def robot_heading(robot):
    return robot.heading + math.radians(ROBOT_HEADING_OFFSET_DEG)


def pos_tol(place):
    return PLACE_TOL_PX.get(place, POS_TOL_PX) if place else POS_TOL_PX


def angle_tol(place):
    return PLACE_ANGLE_TOL_DEG.get(place, ANGLE_TOL_DEG) if place else ANGLE_TOL_DEG


PULSE_PAUSE_S = 0.6          # pause after each small squaring/aiming pulse, so the camera
                             # sees where it really stopped before the next one


class Pulser:
    """Short turning pulses for SMALL heading corrections, with a pause after each so the
    camera can catch up. Learns the pulse length: overshoot (error flips side) -> shorter,
    hardly moved -> longer. Fixes hunting left/right when one pulse turns too far."""

    def __init__(self, pulse_s=0.06, lo=0.02, hi=0.15):
        self.pulse_s, self.lo, self.hi = pulse_s, lo, hi
        self.pulse_end = self.until = 0.0
        self.last_err = None

    def busy(self):
        """A pulse was sent and the camera hasn't seen its full effect yet."""
        return time.time() < self.until

    def cmd(self, err_deg):
        now = time.time()
        sgn = 1 if err_deg > 0 else -1
        if now < self.pulse_end:
            return sgn * TURN_MIN_SPEED
        if now < self.until:
            return 0
        if self.last_err is not None:                  # look at what the last pulse did
            if (self.last_err > 0) != (err_deg > 0):
                self.pulse_s = max(self.lo, self.pulse_s * 0.6)    # overshot: smaller steps
            elif abs(self.last_err) - abs(err_deg) < 0.5:
                self.pulse_s = min(self.hi, self.pulse_s * 1.3)    # barely moved: bigger
        self.last_err = err_deg
        self.pulse_end = now + self.pulse_s
        self.until = now + self.pulse_s + PULSE_PAUSE_S
        return sgn * TURN_MIN_SPEED


def leg_order(place):
    """'xy', 'yx' or '' (straight) for this stop."""
    for prefix, order in LEG_ORDER.items():
        if place and place.startswith(prefix):
            return order
    return ""


def straight_place(place):
    return bool(leg_order(place))


def waypoint_names():
    names = []
    for lst in list(VIA_TO.values()) + list(VIA_FROM.values()):
        for n in lst:
            if n not in names:
                names.append(n)
    return names


def park_heading(marker):
    """Heading to finish in: the tag's, or rounded to the nearest screen axis."""
    if not SNAP_HEADING:
        return marker.heading
    q = math.pi / 2
    return round(marker.heading / q) * q


class Follower:
    """Drives to a parking spot. For stops in LEG_ORDER it goes in an L: first along one screen
    axis to line up with the spot, then straight in along the other axis. After a back-up
    (too much swaying) it starts the L again, so the retry comes in from a new angle."""

    def __init__(self):
        self.mode = "idle"
        self.turn_dir = 1
        self.target = None
        self.aim = None              # point it is driving at right now (corner or spot)
        self.dist = 0.0
        self.leg = None              # "x" / "y" = first leg along that axis, "park" = final
        self.order = ""              # this stop's LEG_ORDER ("xy", "yx" or "")
        self.corner = None           # corner of the L while on the first leg (for drawing)
        self.via = []                # waypoints still to pass on the way to this stop
        self.via_step = 0            # index into VIA_ORDER (+1 = straight at the waypoint)
        self.seen = {}               # every tag in this frame (set by the main loop each frame)
        self.via_cache = {}          # last known spot of each tag waypoint (the robot may cover it)
        self._last_h = None          # circle watchdog: heading last frame,
        self._spin = 0.0             # ...how much it has turned since it last got closer,
        self._best = None            # ...closest it has been to the current aim point,
        self._aim_key = None         # ...and which aim point that was
        self.ap = None               # straight-in approach phase: stage/square/creep/retreat/done
        self.ap_axis = 1             # axis it drives in along (1 = up/down on screen)
        self.ap_side = 1             # +1/-1: which side of the spot the standoff point is
        self.ap_dir = 1              # +1 drive forward into the spot, -1 reverse in
        self.pulser = Pulser()       # small squaring / aiming turns
        self.square_t0 = 0.0
        self.aim_t0 = 0.0
        self.align_t0 = 0.0
        self.aim_place = None        # the REAL stop (e.g. "DRAW 3") when all share one spot: set by
                                     # the main loop each frame, used to turn toward that column
        self.leg_place = None
        self.backing = None          # (start point, start time, why) while backing out
        self.sway = 0                # swings counted near the spot
        self.last_kind = None        # last move: "L", "R" (spin) or "F", "B" (drive)
        self.retries = 0

    def reset(self):
        self.mode = "idle"           # (does NOT cancel a back-out in progress)

    def _circling(self, robot):
        """True if it has turned CIRCLE_MAX_DEG without getting closer to where it's going."""
        h = robot_heading(robot)
        if self._last_h is not None:
            self._spin += abs(wrap(h - self._last_h))
        self._last_h = h
        key = (self.leg_place, len(self.via), self.via_step, self.leg)
        if key != self._aim_key:                 # new leg / waypoint / stop: start over
            self._aim_key, self._best, self._spin = key, None, 0.0
        if self.aim is not None:
            d = float(np.linalg.norm(self.aim - robot.center))
            if self._best is None or d < self._best - 30:
                self._best, self._spin = d, 0.0
        if self._spin > math.radians(CIRCLE_MAX_DEG):
            self._spin, self._best = 0.0, None
            return True
        return False

    def _approach(self, robot, marker):
        """Precise straight-in parking (APPROACH_PLACES): stage -> square -> creep -> done."""
        tgt = self.target
        ax = self.ap_axis
        lat = 1 - ax                                     # the sideways axis
        if self.ap is None:
            # drive in along the screen axis closest to the box's facing; stand off on the
            # side the robot is on now
            h = park_heading(marker)
            self.ap_axis = ax = 1 if abs(math.sin(h)) >= abs(math.cos(h)) else 0
            lat = 1 - ax
            self.ap_side = 1 if robot.center[ax] >= tgt[ax] else -1
            self.ap = "stage"
            self.stage_leg = "lat"
            self.ap_tries = 0
            self.side_f = None
            print("  straight-in approach: line up %d px out, then drive in" % STANDOFF_PX)
        stand = tgt.astype(float).copy()
        stand[ax] += self.ap_side * STANDOFF_PX
        raw_side = float(tgt[lat] - robot.center[lat])   # sideways error from the column line
        self.side_f = raw_side if self.side_f is None else \
            self.side_f + SIDE_SMOOTH * (raw_side - self.side_f)
        side_err = self.side_f                           # smoothed: camera jitter is a few px
        heading = robot_heading(robot)
        goal_h = park_heading(marker)
        self.dist = float(np.linalg.norm(tgt - robot.center))

        if self.ap == "done":
            # still there? (e.g. after a reject turn): back out and redo if it moved; otherwise
            # turn to the heading for this column (or square, for the middle / a single spot)
            if abs(side_err) > APPROACH_ABORT_PX or abs(float(tgt[ax] - robot.center[ax])) > 3 * POS_TOL_PX:
                self.ap = "retreat"
            else:
                aim_h = self._aim_heading(goal_h, heading, lat)
                err = math.degrees(wrap(aim_h - heading))
                aiming = abs(math.degrees(wrap(aim_h - goal_h))) > 0.5
                if aiming:                               # laptop tilts to a column: precise
                    tol = AIM_TOL_DEG if self.mode != "done" else 2 * AIM_TOL_DEG
                else:                                    # just square (autobot tilts itself)
                    if abs(err) > 2 * FINAL_SQUARE_TOL_DEG and self.mode == "done":
                        self.ap = "finish"               # knocked crooked: square up again
                        self.mode = "idle"
                        return 0, 0
                    tol = 2 * FINAL_SQUARE_TOL_DEG
                if (self.mode == "aim" and time.time() - self.aim_t0 > SQUARE_TIMEOUT_S
                        and abs(err) <= 3 * SQUARE_TOL_DEG):
                    tol = 999                            # close enough: never hunt for minutes
                    print("  aiming took over %d s: accepting %+.0f deg" % (SQUARE_TIMEOUT_S, err))
                if abs(err) > tol:
                    if self.mode != "aim":
                        self.aim_t0 = time.time()
                    self.mode = "aim"
                    return self.pulser.cmd(err), 0
                self.mode = "done"
                return 0, 0

        if self.ap == "finish":                          # in place: final squaring (small pulses)
            self.corner = None
            err = math.degrees(wrap(goal_h - heading))
            if self.mode != "finish":
                self.square_t0 = time.time()
            timed_out = (time.time() - self.square_t0 > SQUARE_TIMEOUT_S
                         and abs(err) <= 3 * SQUARE_TOL_DEG)
            if self.mode == "finish" and self.pulser.busy():
                return 0, 0                                # last nudge still settling
            if abs(err) > FINAL_SQUARE_TOL_DEG and not timed_out:
                self.mode = "finish"
                return self.pulser.cmd(err), 0
            print("  parked: %+.0f px sideways, %+.1f deg%s"
                  % (side_err, err, "  (squaring timed out)" if timed_out and abs(err) > FINAL_SQUARE_TOL_DEG else ""))
            self.ap = "done"
            self.mode = "done"
            return 0, 0

        if self.ap == "retreat":                         # straight back out to the standoff line
            self.mode = "retreat"
            self.corner = stand
            if (robot.center[ax] - stand[ax]) * self.ap_side >= -LEG_TOL_PX:
                self.ap = "square" if abs(side_err) <= STAGE_TOL_PX else "stage"
                self.stage_leg = "lat"
                self.mode = "idle"
                return 0, 0
            # keep facing the box while backing out, so it comes straight back
            herr = math.degrees(wrap(goal_h - heading))
            return clamp(CREEP_GAIN * herr, -CREEP_STEER, CREEP_STEER), -self.ap_dir * CREEP_SPEED

        if self.ap == "stage":                           # line up on the column, standing off
            self.corner = stand
            if self.stage_leg == "lat" and abs(float(stand[lat] - robot.center[lat])) <= STAGE_TOL_PX:
                self.stage_leg = "ax"
                self.mode = "idle"
            if self.stage_leg == "ax" and abs(float(stand[lat] - robot.center[lat])) > 2 * STAGE_TOL_PX:
                self.stage_leg = "lat"                   # drifted: fix sideways first (far from the box)
                self.mode = "idle"
            if self.stage_leg == "lat":
                aim = robot.center.astype(float).copy()
                aim[lat] = stand[lat]
                self.aim = aim
                return self._drive_to(robot, aim)
            if abs(float(stand[ax] - robot.center[ax])) > LEG_TOL_PX:
                aim = robot.center.astype(float).copy()
                aim[ax] = stand[ax]
                self.aim = aim
                return self._drive_to(robot, aim)
            self.ap = "square"
            self.mode = "idle"

        if self.ap == "square":                          # face the box squarely
            self.corner = None
            err = math.degrees(wrap(goal_h - heading))
            if self.mode != "square":
                self.square_t0 = time.time()
            timed_out = (time.time() - self.square_t0 > SQUARE_TIMEOUT_S
                         and abs(err) <= 3 * SQUARE_TOL_DEG)   # only accept "close enough"
            if abs(err) > SQUARE_TOL_DEG and not timed_out:
                self.mode = "square"
                if abs(err) > 20:
                    return spin_cmd(err, SQUARE_TOL_DEG, pulse_zone_deg=20), 0
                return self.pulser.cmd(err), 0
            if timed_out and abs(err) > SQUARE_TOL_DEG:
                print("  squaring took over %d s: going in %+.0f deg off" % (SQUARE_TIMEOUT_S, err))
            if abs(side_err) > STAGE_TOL_PX and \
                    abs(float(tgt[ax] - robot.center[ax])) > STANDOFF_PX / 2:
                self.ap, self.stage_leg = "stage", "lat"     # too far off to fix on the way in
                return 0, 0
            # drive in forward if the robot faces the box, else in reverse
            fwd = np.array([math.cos(heading), math.sin(heading)])
            self.ap_dir = 1 if float(fwd @ (tgt - robot.center)) >= 0 else -1
            self.creep_i = 0.0
            self.creep_t = time.time()
            self.ap = "creep"
            self.mode = "idle"

        if self.ap == "creep":                           # straight in, tiny corrections only
            self.corner = None
            self.mode = "creep"
            self.aim = tgt
            to_go = float((tgt[ax] - robot.center[ax]) * -self.ap_side)
            if to_go <= CREEP_STOP_EARLY_PX:
                if abs(side_err) > APPROACH_X_TOL_PX and self.ap_tries < APPROACH_RETRIES:
                    self.ap_tries += 1
                    print("  arrived %+.0f px sideways (allowed %d): back out, in again (try %d)"
                          % (side_err, APPROACH_X_TOL_PX, self.ap_tries + 1))
                    self.ap = "retreat"
                    return 0, 0
                self.ap = "finish"                      # square up once more, in place
                self.mode = "idle"
                print("  in: %+.0f px sideways, %+.0f deg -> squaring up"
                      % (side_err, math.degrees(wrap(goal_h - heading))))
                return 0, 0
            if abs(side_err) > APPROACH_ABORT_PX:
                print("  drifted %d px sideways on the way in: backing out to line up again" % side_err)
                self.ap = "retreat"
                return 0, 0
            facing = heading if self.ap_dir > 0 else heading + math.pi
            if to_go < CREEP_FINAL_PX:
                # last stretch: just straighten out (face the box), slowly
                want = goal_h if self.ap_dir > 0 else goal_h + math.pi
                herr = math.degrees(wrap(want - facing))
                return clamp(CREEP_GAIN * herr, -CREEP_STEER, CREEP_STEER), self.ap_dir * CREEP_FINAL_SPEED
            look = robot.center.astype(float).copy()
            look[lat] = tgt[lat]
            look[ax] = robot.center[ax] - self.ap_side * CREEP_LOOKAHEAD_PX
            bearing = math.atan2(look[1] - robot.center[1], look[0] - robot.center[0])
            err = math.degrees(wrap(bearing - facing))
            now = time.time()
            dt = clamp(now - self.creep_t, 0.0, 0.2)
            self.creep_t = now
            self.creep_i = clamp(self.creep_i + CREEP_I_GAIN * err * dt, -CREEP_I_MAX, CREEP_I_MAX)
            steer = clamp(CREEP_GAIN * err + self.creep_i, -CREEP_STEER, CREEP_STEER)
            return steer, self.ap_dir * CREEP_SPEED
        return 0, 0

    def _aim_heading(self, goal_h, heading, lat):
        """Heading that puts the dispenser exit over this stop's column (ONE_DRAW_SPOT)."""
        d = AIM_DIR.get(self.aim_place, 0) if ONE_DRAW_SPOT else 0
        trim = math.radians(AIM_TRIM_DEG.get(self.aim_place, 0.0))
        if d == 0 or (AIM_DEG is None and EXIT_ARM_MM == 0):
            return goal_h + trim
        if AIM_DEG is not None:
            ang = math.radians(abs(AIM_DEG))
        else:
            ang = math.asin(min(1.0, COLUMN_GAP_MM / abs(EXIT_ARM_MM)))
        # turning clockwise (+) by a small angle moves the exit along "e rotated 90 deg";
        # pick the turn direction that moves it toward the wanted side
        e = np.array([math.cos(goal_h), math.sin(goal_h)]) * (1 if EXIT_ARM_MM > 0 else -1)
        moves = np.array([-e[1], e[0]])
        want = np.zeros(2)
        want[lat] = d
        sign = 1 if float(moves @ want) > 0 else -1
        return goal_h + sign * ang + trim

    def via_point(self, name):
        """Screen point of a waypoint, or None. Tag waypoints remember the last spot seen,
        so it still works while the robot drives over (and hides) the tag."""
        wp = PLACES[name]
        if wp[0] == -1:
            return np.array([wp[1], wp[2]], dtype=float)
        m = self.seen.get(wp[0])
        if m is not None:
            self.via_cache[name] = m.center + wp[1] * m.up + wp[2] * m.right
        return self.via_cache.get(name)

    def start_backup(self, robot, why):
        self.backing = (robot.center.copy(), time.time(), why)
        self.sway = 0
        self.last_kind = None
        print("  backing up ~1 ft: %s" % why)

    def _backup_step(self, robot):
        start, t0, why = self.backing
        moved = float(np.linalg.norm(robot.center - start))
        if moved >= BACKUP_PX or time.time() - t0 > BACKUP_TIMEOUT_S:
            self.backing = None
            self.mode = "idle"
            self.leg = self.order[0] if self.order else "park"     # redo the L from the start
            print("  backed up %d px, driving again" % moved)
            return None
        self.mode = "backup"
        return 0, -BACKUP_SPEED

    def _count_sway(self, cmd, robot):
        """Count direction reversals near the spot. Too many = stuck swaying: back up, retry."""
        steer, thr = cmd
        if thr == 0 and steer != 0:
            kind, slot = ("R" if steer > 0 else "L"), 0      # spin
        elif thr != 0:
            kind, slot = ("F" if thr > 0 else "B"), 1        # drive
        else:
            return cmd                       # pause between pulses: not a move
        if not isinstance(self.last_kind, list):
            self.last_kind = [None, None]    # last spin direction, last drive direction
        flip = {"L": "R", "R": "L", "F": "B", "B": "F"}
        near = float(np.linalg.norm(self.target - robot.center)) < SWAY_ZONE_PX
        if near and self.last_kind[slot] == flip[kind]:
            self.sway += 1
        self.last_kind[slot] = kind
        if self.sway >= SWAY_MAX:
            self.retries += 1
            self.start_backup(robot, "swayed %d times near the spot (retry %d)"
                              % (self.sway, self.retries))
            return self._backup_step(robot) or (0, 0)
        return cmd

    def update(self, robot, marker, fwd_px, right_px, place=None):
        self.target = marker.center + fwd_px * marker.up + right_px * marker.right
        if place != self.leg_place and self.leg_place is not None and place is not None:
            if (any(self.leg_place.startswith(p) for p in BACK_OUT_FROM)
                    and (not BACK_OUT_TO or any(place.startswith(p) for p in BACK_OUT_TO))):
                self.start_backup(robot, "leaving %s for %s" % (self.leg_place, place))
        if place != self.leg_place:          # new stop: waypoints, then its own L
            self.via = []
            for name in VIA_FROM.get(self.leg_place, []) + VIA_TO.get(place, []):
                wp = PLACES.get(name)
                if not wp or (wp[0] == -1 and wp[1] == 0 and wp[2] == 0):
                    print("  waypoint %s not set (python drive_test.py --setup \"%s\"): skipping"
                          % (name, name))
                elif not self.via or self.via[-1] != name:
                    self.via.append(name)
            self.via_step = 0
            if self.via:
                print("  going via %s" % ", ".join(self.via))
            self.sway = 0
            self.retries = 0
            self.last_kind = None
            self.leg_place = place
            self.order = leg_order(place)
            self.leg = self.order[0] if self.order else "park"
            self.mode = "idle"
            self.ap = None
        if self.backing is not None:
            cmd = self._backup_step(robot)
            if cmd is not None:
                self.corner = None
                return cmd
        elif (self.mode not in ("align", "done", "square", "creep", "aim", "retreat", "finish")
              and self.ap not in ("square", "creep", "done", "retreat", "finish")
              and self._circling(robot)):
            if self.via:
                print("  going in circles on the way to %s: skipping it" % self.via[0])
                self.via.pop(0)
                self.via_step = 0
                self.mode = "idle"
            else:
                self.start_backup(robot, "going in circles")
                return 0, 0
        while self.via:                      # waypoints first
            pt = self.via_point(self.via[0])
            if pt is None:
                print("  waypoint %s: tag %d never seen, skipping it"
                      % (self.via[0], PLACES[self.via[0]][0]))
                self.via.pop(0)
                self.via_step = 0
                continue
            if self.via_step < len(VIA_ORDER):
                axis = 0 if VIA_ORDER[self.via_step] == "x" else 1
                d = float(pt[axis] - robot.center[axis])
                if abs(d) > LEG_TOL_PX:
                    self.aim = robot.center.astype(float).copy()
                    self.aim[axis] = pt[axis]
                    self.corner = self.aim
                    self.dist = abs(d)
                    return self._count_sway(self._drive_to(robot, self.aim), robot)
                self.via_step += 1
                self.mode = "idle"
                continue
            d = float(np.linalg.norm(pt - robot.center))
            if d > VIA_TOL_PX:
                self.aim = pt
                self.corner = pt
                self.dist = d
                return self._count_sway(self._drive_to(robot, pt), robot)
            print("  passed waypoint", self.via[0])
            self.via.pop(0)
            self.via_step = 0
            self.mode = "idle"
        if place and any(place.startswith(p) for p in APPROACH_PLACES):
            return self._approach(robot, marker)
        if self.leg in ("x", "y"):
            axis = 0 if self.leg == "x" else 1
            d = float(self.target[axis] - robot.center[axis])
            if abs(d) > LEG_TOL_PX:
                # corner in line with the robot: only this axis changes, so the leg is straight
                self.aim = robot.center.astype(float).copy()
                self.aim[axis] = self.target[axis]
                self.corner = self.aim
                self.dist = abs(d)
                return self._count_sway(self._drive_to(robot, self.aim), robot)
            self.leg = "park"
            self.mode = "idle"
            print("  %s leg done, now straight in" % ("across" if axis == 0 else "up/down"))
        self.corner = None
        self.aim = self.target
        cmd = self._park(robot, marker)
        if self.mode == "done":
            self.sway = 0
            self.last_kind = None
            return cmd
        return self._count_sway(cmd, robot)

    def _park(self, robot, marker):
        heading = robot_heading(robot)
        dist = float(np.linalg.norm(self.target - robot.center))
        self.dist = dist
        settled = self.mode in ("align", "done")
        ptol = pos_tol(self.leg_place) * (1.5 if settled else 1.0)
        if dist <= ptol:
            if not ALIGN_HEADING:
                self.mode = "done"
                return 0, 0
            err_deg = math.degrees(wrap(park_heading(marker) - heading))
            atol = angle_tol(self.leg_place)
            tol = atol * (1.6 if self.mode == "done" else 1.0)
            if self.mode not in ("align", "done"):
                self.align_t0 = time.time()
            if self.mode == "align" and self.pulser.busy():
                return 0, 0                                # last nudge still settling: look again
            if abs(err_deg) <= tol or (time.time() - self.align_t0 > SQUARE_TIMEOUT_S
                                       and abs(err_deg) <= 2 * atol):
                self.mode = "done"
                return 0, 0
            self.mode = "align"
            if abs(err_deg) > 20:
                return spin_cmd(err_deg, atol, pulse_zone_deg=20), 0
            return self.pulser.cmd(err_deg), 0            # small: self-adjusting pulses
        return self._drive_to(robot, self.target)

    def _drive_to(self, robot, point):
        """aruco_follow.py driving: turn / forward / short reverse toward a point."""
        heading = robot_heading(robot)
        delta = point - robot.center
        dist = float(np.linalg.norm(delta))
        bearing = math.atan2(delta[1], delta[0])
        err_deg = math.degrees(wrap(bearing - heading))
        back_err_deg = math.degrees(wrap(bearing - heading - math.pi))
        if self.mode == "reverse" and dist < REVERSE_MAX_DIST_PX and abs(back_err_deg) < REVERSE_EXIT_DEG:
            pass
        elif REVERSE_ENABLED and dist < REVERSE_MAX_DIST_PX and abs(back_err_deg) < REVERSE_ENTER_DEG:
            self.mode = "reverse"
        elif self.mode == "turn" and abs(err_deg) > TURN_EXIT_DEG:
            pass
        elif abs(err_deg) > TURN_ENTER_DEG:
            self.mode = "turn"
            self.turn_dir = 1 if err_deg > 0 else -1
        else:
            self.mode = "forward"
        if self.mode == "reverse":
            return clamp(STEER_GAIN * back_err_deg, -STEER_LIMIT, STEER_LIMIT), -REVERSE_SPEED
        if self.mode == "turn":
            # follow the CURRENT error's sign: if it swings past, it turns back instead of
            # going all the way around
            return spin_cmd(err_deg, TURN_EXIT_DEG), 0
        steer = clamp(STEER_GAIN * err_deg, -STEER_LIMIT, STEER_LIMIT)
        return steer, clamp(DIST_GAIN * dist, MIN_DRIVE_SPEED, DRIVE_SPEED)


_settle = {"until": 0.0, "pulse_end": 0.0}
TURN_PULSE_S = 0.08          # length of one short spin when close to the goal heading


SPIN_PULSE_ZONE_DEG = 40     # closer than this to the goal heading: pulses instead of spinning.
                             # (all turns run at >= 40 % now, so they can't just slow down;
                             # spinning right up to the goal overshoots with the camera delay)
def spin_cmd(err_deg, tol_deg, pulse_zone_deg=None, pulse_s=None):
    """Steer value to spin toward an error of err_deg (> 0 = turn right).
    Far away: spins, slowing down as it gets closer. Close (within 2.5x the tolerance):
    short pulses with a pause between them, so the camera can catch up before the next
    pulse. Without this it overshoots every time and swings side to side."""
    now = time.time()
    a = abs(err_deg)
    speed = clamp(TURN_GAIN * a, TURN_MIN_SPEED, TURN_SPEED)
    cmd = speed if err_deg > 0 else -speed
    zone = max(2.5 * tol_deg, SPIN_PULSE_ZONE_DEG) if pulse_zone_deg is None else pulse_zone_deg
    if a >= zone:                                  # far: just spin
        _settle["pulse_end"] = _settle["until"] = 0.0
        return cmd
    if now < _settle["pulse_end"]:                 # in a pulse
        return cmd
    if now < _settle["until"]:                     # pausing: let the picture catch up
        return 0
    p = TURN_PULSE_S if pulse_s is None else pulse_s
    _settle["pulse_end"] = now + p                 # start the next pulse
    _settle["until"] = now + p + TURN_SETTLE_S
    return cmd


def reject_turn(robot, start_heading, stopped):
    """Spin right until the robot has turned REJECT_MIN_DEG..REJECT_MAX_DEG from where it was
    parked. Returns (cmd, turned_deg). cmd (0, 0) = inside the window."""
    turned = math.degrees(wrap(robot_heading(robot) - start_heading))   # > 0 = turned right
    slack = REJECT_SLACK_DEG if stopped else 0
    if REJECT_MIN_DEG - slack <= turned <= REJECT_MAX_DEG + slack:
        return (0, 0), turned
    if turned < REJECT_MIN_DEG:
        return (TURN_SPEED, 0), turned        # not far enough: keep turning right
    return (-TURN_SPEED, 0), turned           # too far: come back left


# ---------------------------------------------------------------------
# Laptop side of the job: route, waiting for the autobot, reject turns
# ---------------------------------------------------------------------
class Mission:
    """States:
      load     waiting for you to load the marbles and press g
      prespin  GO sent, waiting for READY
      drive    driving to route[i]
      wait     parked, told the autobot, waiting for OK / T R / T B / N
      turn     turning right (70..110 deg counts) for a wrong marble
      repark   driving back to the parked spot + heading after a reject
      reload   out of marbles: driving to LOAD, then waiting for g
      done     finished
    """

    def __init__(self, radio, order, route, zones):
        self.radio = radio
        self.order = order
        self.route = route
        self.zones = zones
        self.i = 0
        self.state = "load"
        self.queue = "".join(CODE.get(n, "?") for n, _, _ in order) + "|" + (zones or "???")
        self.marble = None
        self.note = ""
        self.turn_goal = None
        self.turn_start = None
        self.turned_deg = 0.0
        self.arrive_since = None
        self.want_photo = False
        self.rejects = 0
        self.draw_done = 0           # drawing marbles the autobot said OK for
        self.zones_done = ""         # zone letters it said OK for
        self.radio.rc_text = "Q " + self.queue.replace("|", "")

    @property
    def place(self):
        return self.route[self.i] if self.i < len(self.route) else None

    def target_place(self):
        """Where the follower should drive now (None = stand still)."""
        if self.state in ("drive", "repark"):
            return self.place
        if self.state == "reload":
            return "LOAD"
        return None

    def set_state(self, state, why=""):
        self.state = state
        self.arrive_since = None
        print("[%s] %s%s" % (state, self.place or "-", ("  (" + why + ")") if why else ""))

    def on_connect(self):
        self.radio.send("L " + "".join(CODE.get(n, "?") for n, _, _ in self.order))
        if self.zones:
            self.radio.send("Z " + self.zones)
        if self.state not in ("load", "prespin"):
            # reconnect in the middle of the run (the autobot may have reset): tell it how far
            # we got, so it doesn't start the list again or pre-spin a second time
            self.radio.send("P %d %s" % (self.draw_done, self.zones_done or "-"))
            if self.state in ("wait", "turn", "repark"):
                self.set_state("drive", "reconnected: park again and re-check")

    def go_pressed(self):
        if self.state in ("load", "reload", "reload-wait"):
            self.radio.send("GO")
            self.set_state("prespin", "waiting for READY")

    def on_status(self, text):
        print("autobot:", text)
        if text == "READY":
            if self.state in ("prespin", "load", "reload", "reload-wait"):
                self.set_state("drive")
        elif text.startswith("OK "):
            if text[3:].strip() == self.place:
                if self.place.startswith("DRAW"):
                    self.draw_done += 1
                elif self.place.startswith("ZONE"):
                    self.zones_done += self.place.split()[-1]
                self.i += 1
                self.marble = None
                self.set_state("drive" if self.place else "done")
        elif text == "T R":
            self.turn_goal = None                 # set from the robot's heading on the next frame
            self.turn_start = None
            self.rejects += 1
            self.set_state("turn", "wrong marble %s" % (self.marble or "?"))
        elif text == "T B":
            self.set_state("repark")
        elif text == "N":
            self.set_state("reload", "out of marbles: reload at the dock, then press g")
        elif text.startswith("Q "):
            self.queue = text[2:].strip()
            self.radio.rc_text = "Q " + self.queue.replace("|", "")
        elif text.startswith("M "):
            self.marble = text[2:].strip()
        elif text.startswith("Z "):
            self.zones = text[2:].strip()
        elif text.startswith("E "):
            self.note = text[2:]
        elif text == "D":
            self.set_state("done")
            self.want_photo = True
            self.radio.rc_text = "Q "
            print("ALL DONE - saving", PHOTO_FILE)

    def parked(self):
        """The follower reached the target and held still for ARRIVE_HOLD_S."""
        if self.state == "drive":
            self.radio.send("A " + self.place)
            self.set_state("wait", "checking marble")
        elif self.state == "repark":
            self.radio.send("T OK")
            self.set_state("wait", "back in place")
        elif self.state == "reload":
            print(">>> Autobot is at the Loading Dock: reload the marbles, then press g <<<")
            self.state = "reload-wait"

    def turned(self):
        if self.state == "turn":
            self.radio.send("T OK")
            self.set_state("wait", "turned %d deg, autobot throws the marble out" % self.turned_deg)


def draw_overlay(frame, robot, follower, mission, cmd, radio, running, marker, spot):
    if robot is not None:
        c = tuple(int(v) for v in robot.center)
        fwd = robot_heading(robot)
        cv2.arrowedLine(frame, c, (int(c[0] + 60 * math.cos(fwd)), int(c[1] + 60 * math.sin(fwd))),
                        (0, 255, 0), 2)
        if mission.state == "turn" and mission.turn_goal is not None:
            g = mission.turn_goal
            cv2.arrowedLine(frame, c, (int(c[0] + 60 * math.cos(g)), int(c[1] + 60 * math.sin(g))),
                            (0, 128, 255), 2)
    if marker is not None:          # stop marker: its top (blue arrow), like aruco_follow.py
        c = tuple(int(v) for v in marker.center)
        cv2.arrowedLine(frame, c, (int(c[0] + 60 * math.cos(marker.heading)),
                                   int(c[1] + 60 * math.sin(marker.heading))), (255, 128, 0), 2)
    for name in waypoint_names():          # waypoints: small yellow circles
        pt = follower.via_point(name)
        if pt is not None:
            x, y = int(pt[0]), int(pt[1])
            cv2.circle(frame, (x, y), VIA_TOL_PX, (0, 255, 255), 1)
            cv2.putText(frame, name, (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    if marker is not None and spot is not None and mission.state != "turn":
        # parking spot from THIS frame's marker (same as aruco_follow.py's target_point)
        p = marker.center + spot[1] * marker.up + spot[2] * marker.right
        t = tuple(int(v) for v in p)
        cv2.circle(frame, t, pos_tol(follower.leg_place), (0, 0, 255), 2)
        if robot is not None:
            rc = tuple(int(v) for v in robot.center)
            if follower.corner is not None:
                corner = tuple(int(v) for v in follower.corner)   # the L: first leg, then in
                cv2.line(frame, rc, corner, (0, 0, 255), 1)
                cv2.line(frame, corner, t, (0, 0, 255), 1)
                cv2.circle(frame, corner, 6, (0, 0, 255), -1)
            else:
                cv2.line(frame, rc, t, (0, 0, 255), 1)
    lines = [
        "autobot: %s   rc car: %s" % ("connected" if radio.auto_connected else "searching...",
                                       "connected" if radio.rc_connected else ("searching..." if RCCAR_ENABLED else "off")),
        "%s  stop %d/%d: %s%s" % (mission.state.upper(), min(mission.i + 1, len(mission.route)),
                                  len(mission.route), mission.place or "-", "" if running else "  PAUSED"),
        "mode %s  leg %s  steer %+d  throttle %+d%s" % (
            follower.mode, ("via " + follower.via[0]) if follower.via else (follower.leg or "-"),
            int(cmd[0]), int(cmd[1]),
            ("  turned %+.0f deg (ok %d..%d)" % (mission.turned_deg, REJECT_MIN_DEG, REJECT_MAX_DEG))
            if mission.state == "turn" else ""),
        "still to dispense: %s   marble: %s   zones: %s   rejects: %d" % (
            mission.queue or "-", mission.marble or "-", mission.zones or "?", mission.rejects),
    ]
    if mission.state == "load":
        lines.append("load the marbles in the printed order, then press g")
    if mission.state == "reload-wait":
        lines.append("RELOAD the marbles, then press g")
    if mission.note:
        lines.append(mission.note)
    for i, text in enumerate(lines):
        cv2.putText(frame, text, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)


def open_camera():
    cam = cv2.VideoCapture(CAMERA_INDEX)
    if not cam.isOpened():
        print("Could not open camera", CAMERA_INDEX)
        return None
    if CAMERA_MJPG:
        cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
    cam.set(cv2.CAP_PROP_AUTOFOCUS, 1 if CAMERA_AUTOFOCUS else 0)
    if CAMERA_FOCUS is not None:
        cam.set(cv2.CAP_PROP_FOCUS, CAMERA_FOCUS)
    if CAMERA_SHARPNESS is not None:
        cam.set(cv2.CAP_PROP_SHARPNESS, CAMERA_SHARPNESS)
    print("Camera size: %dx%d (asked for %dx%d)" % (cam.get(cv2.CAP_PROP_FRAME_WIDTH),
          cam.get(cv2.CAP_PROP_FRAME_HEIGHT), CAMERA_WIDTH, CAMERA_HEIGHT))
    return cam


def make_detector():
    p = cv2.aruco.DetectorParameters()
    p.minMarkerPerimeterRate = 0.01          # find small / far markers (default 0.03)
    p.adaptiveThreshWinSizeMin = 3
    p.adaptiveThreshWinSizeMax = 53
    p.adaptiveThreshWinSizeStep = 4
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX   # steadier corners and headings
    p.errorCorrectionRate = 0.8
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), p)


_clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))


def find_markers(detector, frame):
    """detectMarkers on a cleaned-up gray image; corners come back in frame pixels."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if DETECT_SHARPEN:
        gray = _clahe.apply(gray)
        blur = cv2.GaussianBlur(gray, (0, 0), 2)
        gray = cv2.addWeighted(gray, 1.6, blur, -0.6, 0)      # unsharp mask
    if DETECT_UPSCALE and DETECT_UPSCALE != 1.0:
        gray = cv2.resize(gray, None, fx=DETECT_UPSCALE, fy=DETECT_UPSCALE,
                          interpolation=cv2.INTER_CUBIC)
    corners, ids, rej = detector.detectMarkers(gray)
    if DETECT_UPSCALE and DETECT_UPSCALE != 1.0 and ids is not None:
        corners = tuple(c / DETECT_UPSCALE for c in corners)
    return corners, ids, rej


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image", nargs="?", default="goal.jpg")
    ap.add_argument("--zones", help="zone colors A,B,C as letters, e.g. rwg (r g b k w). Normally from MQTT.")
    ap.add_argument("--camera", type=int, default=None,
                    help="camera number (default CAMERA_INDEX). Yeongkyu's laptop: --camera 2")
    args = ap.parse_args()
    global CAMERA_INDEX
    if args.camera is not None:
        CAMERA_INDEX = args.camera
    if args.zones and (len(args.zones) != 3 or any(c not in "rgbkw" for c in args.zones)):
        sys.exit("--zones must be 3 letters from r g b k w, e.g. --zones rwg")

    load_places()
    order, route = make_plan(args.image)
    radio = Radio()
    mission = Mission(radio, order, route, args.zones)
    radio.start()

    cam = open_camera()
    if cam is None:
        return
    detector = make_detector()
    follower = Follower()
    running = True
    cmd = (0, 0)
    last_seen = 0.0
    was_connected = False
    clicked = {"marker": None, "name": None}

    view = {"scale": 1.0}             # window size / camera size (clicks are scaled back)

    def on_click(event, x, y, flags, param):
        x, y = x / view["scale"], y / view["scale"]
        m, name = clicked["marker"], clicked["name"]
        if event == cv2.EVENT_LBUTTONDOWN and m is not None and name:
            d = np.array([x, y], dtype=float) - m.center
            fwd, right = int(round(float(d @ m.up))), int(round(float(d @ m.right)))
            PLACES[name] = (PLACES[name][0], fwd, right)
            follower.reset()
            save_place(name)
            print("Parking spot set and saved to %s. Or paste into PLACES:" % PLACES_FILE)
            print('    "%s": (%d, %d, %d),' % (name, PLACES[name][0], fwd, right))

    cv2.namedWindow("mission control")
    cv2.setMouseCallback("mission control", on_click)

    fps_n, fps_t = 0, time.time()
    try:
        while True:
            if PRINT_FPS:
                fps_n += 1
                if time.time() - fps_t >= 2.0:
                    print("camera: %.1f frames/s" % (fps_n / (time.time() - fps_t)))
                    fps_n, fps_t = 0, time.time()
            # ---- Bluetooth events ----
            if radio.auto_connected and not was_connected:
                mission.on_connect()
            was_connected = radio.auto_connected
            while not radio.auto_in.empty():
                mission.on_status(radio.auto_in.get())
                follower.reset()

            ret, frame = cam.read()
            if not ret:
                break
            if FLIP_FRAME:
                frame = cv2.flip(frame, 1)
            clean = frame.copy()
            corners, ids, _ = find_markers(detector, frame)
            found = {}
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                for c, i in zip(corners, ids.flatten()):
                    found[int(i)] = Marker(c)

            robot = found.get(ROBOT_ID)
            follower.seen = found
            for wname in waypoint_names():
                follower.via_point(wname)      # remember where waypoint tags are (robot may hide them)
            now = time.time()
            target = mission.target_place()
            name, spot = spot_of(target) if target else (None, None)
            marker = found.get(spot[0]) if spot else None
            clicked["marker"], clicked["name"] = (marker, name) if marker is not None else (None, None)
            if marker is None and mission.place:                    # allow clicking while waiting too
                n2, s2 = spot_of(mission.place)
                if s2 and found.get(s2[0]) is not None:
                    clicked["marker"], clicked["name"] = found[s2[0]], n2

            if not running:
                cmd = (0, 0)
                follower.reset()
                mission.arrive_since = None
            elif mission.state == "turn":
                if robot is not None:
                    last_seen = now
                    if mission.turn_start is None:
                        mission.turn_start = robot_heading(robot)
                        mission.turn_goal = mission.turn_start + math.radians(REJECT_TURN_DEG)
                    cmd, mission.turned_deg = reject_turn(robot, mission.turn_start,
                                                          mission.arrive_since is not None)
                    if cmd == (0, 0):
                        mission.arrive_since = mission.arrive_since or now
                        if now - mission.arrive_since >= TURN_HOLD_S:
                            mission.turned()
                    else:
                        mission.arrive_since = None
                elif now - last_seen > MARKER_LOST_GRACE_S:
                    cmd = (0, 0)
            elif spot is not None and robot is not None and marker is not None:
                last_seen = now
                follower.aim_place = target
                cmd = follower.update(robot, marker, spot[1], spot[2], name)
                if follower.mode == "done":
                    cmd = (0, 0)
                    mission.arrive_since = mission.arrive_since or now
                    if now - mission.arrive_since >= ARRIVE_HOLD_S:
                        mission.parked()
                        follower.reset()
                else:
                    mission.arrive_since = None
            elif spot is None or now - last_seen > MARKER_LOST_GRACE_S:
                cmd = (0, 0)                     # waiting, or a marker is out of view: stand still
                if spot is None:
                    follower.reset()

            radio.drive(*cmd)

            if mission.want_photo:
                cv2.imwrite(PHOTO_FILE, clean)
                print("saved", PHOTO_FILE)
                mission.want_photo = False

            draw_overlay(frame, robot, follower, mission, cmd, radio, running,
                         marker, spot)
            h, w = frame.shape[:2]
            view["scale"] = min(1.0, SHOW_WIDTH / float(w)) if SHOW_WIDTH else 1.0
            if view["scale"] < 1.0:
                frame = cv2.resize(frame, None, fx=view["scale"], fy=view["scale"],
                                   interpolation=cv2.INTER_AREA)
            cv2.imshow("mission control", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                running = not running
                print("RUNNING" if running else "PAUSED")
            if key == ord("g"):
                mission.go_pressed()
            if key == ord("a"):                 # pretend we parked (test without driving)
                mission.parked()
            if key == ord("t"):                 # pretend the reject turn finished
                mission.turned()
                if mission.state == "repark":
                    mission.parked()
            if key == ord("n") and mission.place:
                print("skipping", mission.place)
                mission.i += 1
                mission.set_state("drive" if mission.place else "done")
            if key == ord("p"):
                mission.want_photo = True
    finally:
        radio.stop()
        cam.release()
        cv2.destroyAllWindows()
        cv2.waitKey(1)


if __name__ == "__main__":
    main()