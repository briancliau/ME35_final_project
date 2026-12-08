"""
mission_control.py - runs on the LAPTOP (regular Python 3.9+, not MicroPython).

    pip install opencv-python bleak numpy pillow
    python mission_control.py goal.jpg                 (zone colors come over MQTT to the autobot)
    python mission_control.py goal.jpg --zones rgb     (or type them here: zone A red, B green, C blue)

1. Reads goal.jpg with marble_colors.py and turns the 3x3 picture into the drop order
   (lane 1 slots 1-3, then lane 2, then lane 3).
2. Bluetooth to the AUTOBOT: sends the list, then drives it with the overhead camera
   (ArUco DICT_4X4_50) to wherever the autobot asks ("G LOAD", "G DRAW 2", ...).
   When it is parked it tells the autobot ("A DRAW 2"); the autobot checks the marble
   color, drops it and asks for the next place.
3. Bluetooth to the RC CAR: sends the marbles still needed ("Q rgk..."), so its LEDs show
   which marble to put in the loading zone next.

Markers: 1 loading zone, 2 drawing corner, 3/4/5 zones A/B/C, 6 reject spot, 8 on the autobot.

Keys (click the video window first):
    q quit   space pause/resume   a "arrived" by hand (skip driving, for testing)
"""

import argparse
import asyncio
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
# ---------- Drawing ----------
# Order inside a lane: "top_first" = picture row 1, 2, 3 ; "bottom_first" = row 3, 2, 1.
# Pick the one that matches which end of the lane the first marble ends up at.
LANE_ROW_ORDER = "top_first"
# Picture column -> lane. Column 1 (left) = lane 1 by default.
COLUMNS_LEFT_TO_RIGHT = True

# ---------- BLE (must match autobot/main.py and rc_car/main.py) ----------
AUTOBOT_NAME = "AUTOBOT"
AUTOBOT_DRIVE_UUID = "6e0a0202-0000-4c0e-9c52-0d1c5a7a0001"
AUTOBOT_CMD_UUID = "6e0a0203-0000-4c0e-9c52-0d1c5a7a0001"
AUTOBOT_STATUS_UUID = "6e0a0204-0000-4c0e-9c52-0d1c5a7a0001"
RCCAR_ENABLED = False        # True only if the RC car runs with LAPTOP_LIST = True. While this is
                             # on, the laptop keeps SCANNING for the car, and scanning while connected
                             # to the autobot is a common cause of the autobot dropping.
RCCAR_NAME = "RC-CAR"
RCCAR_CMD_UUID = "6e0a0302-0000-4c0e-9c52-0d1c5a7a0001"
SEND_HZ = 20
SCAN_TIMEOUT_S = 5.0
RECONNECT_DELAY_S = 1.0

# ---------- Camera / markers ----------
CAMERA_INDEX = 0
FLIP_FRAME = True
ROBOT_ID = 8
MARKER_LOST_GRACE_S = 0.2
ARRIVE_HOLD_S = 0.5           # must stay "parked" this long before telling the autobot

# Where to park for each place: (marker id, right_px, up_px) in that marker's own frame
# (right = the printed marker's right side, up = its top). GUESSES: measure on the floor.
PLACES = {
    "LOAD":   (1, 150, 0),
    "HOME":   (1, 150, 0),     # loading dock at the end (photo)
    "DRAW 1": (2, 150, -80),   # three lanes beside the drawing-corner marker
    "DRAW 2": (2, 150, 0),
    "DRAW 3": (2, 150, 80),
    "ZONE A": (3, 150, 0),
    "ZONE B": (4, 150, 0),
    "ZONE C": (5, 150, 0),
    "REJECT": (6, 150, 0),
}
ALIGN_HEADING = True
POS_TOL_PX = 20
ANGLE_TOL_DEG = 10
ROBOT_HEADING_OFFSET_DEG = 0

# ---------- Driving (same as aruco_cam.py) ----------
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

CODE = {"red": "r", "green": "g", "blue": "b", "black": "k"}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------------
# Goal picture -> drop order
# ---------------------------------------------------------------------
def goal_to_slots(path):
    """9-char string in drop order: lane 1 slot 1..3, lane 2 ..., '.' = empty cell."""
    grid = marble_colors.read_goal(path)              # grid[row][col] = (name, rgb)
    cols = range(3) if COLUMNS_LEFT_TO_RIGHT else range(2, -1, -1)
    rows = range(3) if LANE_ROW_ORDER == "top_first" else range(2, -1, -1)
    slots = ""
    for c in cols:
        for r in rows:
            slots += CODE.get(grid[r][c][0], ".")
    print("Goal picture:")
    for r in range(3):
        print("   " + "  ".join("%-6s" % grid[r][c][0] for c in range(3)))
    order = ["(%d,%d) %s" % (i // 3 + 1, i % 3 + 1, ch) for i, ch in enumerate(slots)]
    print("Drop order (lane, slot):", ", ".join(order))
    if "." in slots:
        print("NOTE: the picture has empty cells; they are skipped.")
    return slots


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
# Markers and driving (from aruco_cam.py, now to any place in PLACES)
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


class Follower:
    def __init__(self):
        self.mode = "idle"
        self.target = None
        self.dist = 0.0

    def reset(self):
        self.mode = "idle"

    def update(self, robot, marker, right_px, up_px):
        self.target = marker.center + right_px * marker.right + up_px * marker.up
        robot_heading = robot.heading + math.radians(ROBOT_HEADING_OFFSET_DEG)
        delta = self.target - robot.center
        dist = float(np.linalg.norm(delta))
        self.dist = dist
        settled = self.mode in ("align", "done")
        pos_tol = POS_TOL_PX * (1.5 if settled else 1.0)

        if dist <= pos_tol:
            if not ALIGN_HEADING:
                self.mode = "done"
                return 0, 0
            err_deg = math.degrees(wrap(marker.heading - robot_heading))
            tol = ANGLE_TOL_DEG * (2.0 if self.mode == "done" else 1.0)
            if abs(err_deg) <= tol:
                self.mode = "done"
                return 0, 0
            self.mode = "align"
            return (TURN_SPEED if err_deg > 0 else -TURN_SPEED), 0

        bearing = math.atan2(delta[1], delta[0])
        err_deg = math.degrees(wrap(bearing - robot_heading))
        back_err_deg = math.degrees(wrap(bearing - robot_heading - math.pi))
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
            return clamp(STEER_GAIN * back_err_deg, -STEER_LIMIT, STEER_LIMIT), -REVERSE_SPEED
        if self.mode == "turn":
            return (TURN_SPEED if err_deg > 0 else -TURN_SPEED), 0
        steer = clamp(STEER_GAIN * err_deg, -STEER_LIMIT, STEER_LIMIT)
        return steer, clamp(DIST_GAIN * dist, MIN_DRIVE_SPEED, DRIVE_SPEED)


# ---------------------------------------------------------------------
# Mission state on the laptop side (the autobot decides, the laptop drives)
# ---------------------------------------------------------------------
class Mission:
    def __init__(self, radio, slots, zones):
        self.radio = radio
        self.slots = slots
        self.zones = zones
        self.place = None          # where the autobot asked to go
        self.waiting = False       # parked, told the autobot, waiting for its next "G"
        self.queue = "".join(c for c in slots if c != ".") + (zones or "???")
        self.marble = None
        self.note = ""
        self.finished = False
        self.list_sent = False
        self.radio.rc_text = "Q " + self.queue

    def on_connect(self):
        self.radio.auto_out.put("L " + self.slots)
        if self.zones:
            self.radio.auto_out.put("Z " + self.zones)
        self.list_sent = True

    def on_status(self, text):
        print("autobot:", text)
        if text.startswith("G "):
            self.place = text[2:].strip()
            self.waiting = False
            self.note = ""
        elif text.startswith("Q "):
            self.queue = text[2:].strip()
            self.radio.rc_text = "Q " + self.queue
        elif text.startswith("M "):
            self.marble = text[2:].strip()
        elif text.startswith("Z "):
            self.zones = text[2:].strip()
        elif text.startswith("E "):
            self.note = text[2:]
        elif text == "D":
            self.finished = True
            self.place = None
            self.radio.rc_text = "Q "
            print("ALL DONE - take the photo (drawing.jpg)")

    def arrived(self):
        if self.place and not self.waiting:
            print("parked at", self.place)
            self.radio.auto_out.put("A " + self.place)
            self.waiting = True


def draw_overlay(frame, robot, follower, mission, cmd, radio, running):
    if robot is not None:
        c = tuple(int(v) for v in robot.center)
        fwd = robot.heading + math.radians(ROBOT_HEADING_OFFSET_DEG)
        cv2.arrowedLine(frame, c, (int(c[0] + 60 * math.cos(fwd)), int(c[1] + 60 * math.sin(fwd))),
                        (0, 255, 0), 2)
    if follower.target is not None and mission.place and not mission.waiting:
        t = tuple(int(v) for v in follower.target)
        cv2.circle(frame, t, POS_TOL_PX, (0, 0, 255), 2)
        if robot is not None:
            cv2.line(frame, tuple(int(v) for v in robot.center), t, (0, 0, 255), 1)
    lines = [
        "autobot: %s   rc car: %s" % ("connected" if radio.auto_connected else "searching...",
                                       "connected" if radio.rc_connected else "searching..."),
        "going to: %s%s%s" % (mission.place or "-", "  (parked, waiting)" if mission.waiting else "",
                              "" if running else "  PAUSED"),
        "mode %s  steer %+d  throttle %+d" % (follower.mode, int(cmd[0]), int(cmd[1])),
        "still needed: %s   carrying: %s   zones: %s" % (mission.queue or "-", mission.marble or "-",
                                                         mission.zones or "?"),
    ]
    if mission.note:
        lines.append(mission.note)
    if mission.finished:
        lines.append("ALL DONE")
    for i, text in enumerate(lines):
        cv2.putText(frame, text, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image", nargs="?", default="goal.jpg")
    ap.add_argument("--zones", help="zone colors A,B,C as letters, e.g. rgb (r g b k). Normally from MQTT.")
    args = ap.parse_args()
    if args.zones and (len(args.zones) != 3 or any(c not in "rgbk" for c in args.zones)):
        sys.exit("--zones must be 3 letters from r g b k, e.g. --zones rkb")

    slots = goal_to_slots(args.image)
    radio = Radio()
    mission = Mission(radio, slots, args.zones)
    radio.start()

    cam = cv2.VideoCapture(CAMERA_INDEX)
    if not cam.isOpened():
        print("Could not open camera", CAMERA_INDEX)
        return
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                       cv2.aruco.DetectorParameters())
    follower = Follower()
    running = True
    cmd = (0, 0)
    last_seen = 0.0
    done_since = None
    was_connected = False

    try:
        while True:
            # Bluetooth events
            if radio.auto_connected and not was_connected:
                mission.on_connect()
            was_connected = radio.auto_connected
            while not radio.auto_in.empty():
                mission.on_status(radio.auto_in.get())
                follower.reset()
                done_since = None

            ret, frame = cam.read()
            if not ret:
                break
            if FLIP_FRAME:
                frame = cv2.flip(frame, 1)
            corners, ids, _ = detector.detectMarkers(frame)
            found = {}
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                for c, i in zip(corners, ids.flatten()):
                    found[int(i)] = Marker(c)

            robot = found.get(ROBOT_ID)
            now = time.time()
            place = mission.place if (mission.place and not mission.waiting) else None
            spot = PLACES.get(place) if place else None
            marker = found.get(spot[0]) if spot else None

            if not running or spot is None:
                cmd = (0, 0)
                follower.reset()
                done_since = None
            elif robot is not None and marker is not None:
                last_seen = now
                cmd = follower.update(robot, marker, spot[1], spot[2])
                if follower.mode == "done":
                    done_since = done_since or now
                    if now - done_since >= ARRIVE_HOLD_S:
                        mission.arrived()
                        cmd = (0, 0)
                else:
                    done_since = None
            elif now - last_seen > MARKER_LOST_GRACE_S:
                cmd = (0, 0)
                follower.reset()

            radio.drive(*cmd)
            draw_overlay(frame, robot, follower, mission, cmd, radio, running)
            cv2.imshow("mission control", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                running = not running
                print("RUNNING" if running else "PAUSED")
            if key == ord("a"):
                mission.arrived()
    finally:
        radio.stop()
        cam.release()
        cv2.destroyAllWindows()
        cv2.waitKey(1)


if __name__ == "__main__":
    main()
