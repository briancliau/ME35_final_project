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
CAMERA_INDEX = 0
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
}
PLACES_FILE = "places.json"  # clicked spots are saved here and loaded at every start
                             # (they win over the numbers above; delete the file to go back)
ONE_DRAW_SPOT = False        # True = park at "DRAW 2" for every lane (autobot turns to the chute,
                             # chutes.USE_IN_MISSION = True on the autobot). Keep both the same.
ALIGN_HEADING = True         # finish each stop facing the same way as the marker
POS_TOL_PX = 20               # same as your working aruco_follow.py
ANGLE_TOL_DEG = 10
ROBOT_HEADING_OFFSET_DEG = 0

# ---------- Reject turn (wrong marble) ----------
REJECT_TURN_DEG = 90         # turn right this much before the wrong marble is dispensed
REJECT_TOL_DEG = 8           # "turned enough" when within this of the goal heading
TURN_HOLD_S = 0.4            # ...for this long

# ---------- Driving (same as aruco_follow.py) ----------
DRIVE_SPEED = 45
MIN_DRIVE_SPEED = 30
REVERSE_SPEED = 40
TURN_SPEED = 40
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


class Follower:
    def __init__(self):
        self.mode = "idle"
        self.turn_dir = 1
        self.target = None
        self.dist = 0.0

    def reset(self):
        self.mode = "idle"

    def update(self, robot, marker, fwd_px, right_px):
        self.target = marker.center + fwd_px * marker.up + right_px * marker.right
        heading = robot_heading(robot)
        delta = self.target - robot.center
        dist = float(np.linalg.norm(delta))
        self.dist = dist
        settled = self.mode in ("align", "done")
        pos_tol = POS_TOL_PX * (1.5 if settled else 1.0)

        if dist <= pos_tol:
            if not ALIGN_HEADING:
                self.mode = "done"
                return 0, 0
            err_deg = math.degrees(wrap(marker.heading - heading))
            tol = ANGLE_TOL_DEG * (2.0 if self.mode == "done" else 1.0)
            if abs(err_deg) <= tol:
                self.mode = "done"
                return 0, 0
            self.mode = "align"
            return (TURN_SPEED if err_deg > 0 else -TURN_SPEED), 0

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
            return self.turn_dir * TURN_SPEED, 0
        steer = clamp(STEER_GAIN * err_deg, -STEER_LIMIT, STEER_LIMIT)
        return steer, clamp(DIST_GAIN * dist, MIN_DRIVE_SPEED, DRIVE_SPEED)


def turn_to(robot, goal_heading):
    """Spin in place toward goal_heading (radians). Returns (cmd, error_deg)."""
    err_deg = math.degrees(wrap(goal_heading - robot_heading(robot)))
    if abs(err_deg) <= REJECT_TOL_DEG:
        return (0, 0), err_deg
    return ((TURN_SPEED if err_deg > 0 else -TURN_SPEED), 0), err_deg   # > 0 = turn right


# ---------------------------------------------------------------------
# Laptop side of the job: route, waiting for the autobot, reject turns
# ---------------------------------------------------------------------
class Mission:
    """States:
      load     waiting for you to load the marbles and press g
      prespin  GO sent, waiting for READY
      drive    driving to route[i]
      wait     parked, told the autobot, waiting for OK / T R / T B / N
      turn     turning REJECT_TURN_DEG right for a wrong marble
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
            self.set_state("wait", "turned %d deg, autobot throws the marble out" % REJECT_TURN_DEG)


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
    if marker is not None and spot is not None and mission.state != "turn":
        # parking spot from THIS frame's marker (same as aruco_follow.py's target_point)
        p = marker.center + spot[1] * marker.up + spot[2] * marker.right
        t = tuple(int(v) for v in p)
        cv2.circle(frame, t, POS_TOL_PX, (0, 0, 255), 2)
        if robot is not None:
            cv2.line(frame, tuple(int(v) for v in robot.center), t, (0, 0, 255), 1)
    lines = [
        "autobot: %s   rc car: %s" % ("connected" if radio.auto_connected else "searching...",
                                       "connected" if radio.rc_connected else ("searching..." if RCCAR_ENABLED else "off")),
        "%s  stop %d/%d: %s%s" % (mission.state.upper(), min(mission.i + 1, len(mission.route)),
                                  len(mission.route), mission.place or "-", "" if running else "  PAUSED"),
        "mode %s  steer %+d  throttle %+d" % (follower.mode, int(cmd[0]), int(cmd[1])),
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
    args = ap.parse_args()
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

    try:
        while True:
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
                    if mission.turn_goal is None:
                        mission.turn_goal = robot_heading(robot) + math.radians(REJECT_TURN_DEG)
                    cmd, err = turn_to(robot, mission.turn_goal)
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
                cmd = follower.update(robot, marker, spot[1], spot[2])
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
 