# aruco_follow.py - runs on the LAPTOP (Python 3.9+)
#
#   pip install opencv-python bleak numpy
#
# Tracks ArUco markers (DICT_4X4_50) with the webcam: marker 8 = the robot,
# the others are stationary. The robot is driven over Bluetooth LE (robot.py on
# the ESP32) to the parking spot of each marker in ROUTE, one after the other
# (default: marker 1, then marker 2).
#
# Keys (click the video window first):
#   q = quit   space = pause / resume   r = restart the route from the first marker
#   n = skip to the next marker
# Mouse: LEFT-CLICK where the robot should park at the CURRENT marker
#        -> prints the TARGETS line to paste.
#
# Camera must look DOWN at the floor, with both markers lying flat and visible.
# Stick marker 8 on the robot's top. By default the TOP of the printed marker
# must point to the FRONT of the robot (otherwise set ROBOT_HEADING_OFFSET_DEG).
 
import asyncio
import math
import struct
import threading
import time
 
import cv2
import numpy as np
from bleak import BleakClient, BleakScanner
 
# =====================================================================
# SETTINGS - everything you may want to change is in this block
# =====================================================================
 
# ---------- BLE (must match robot.py) ----------
DEVICE_NAME = "ARUCO-BOT"
DRIVE_UUID = "6e0a0102-0000-4c0e-9c52-0d1c5a7a0001"
SCAN_TIMEOUT_S = 5.0
SEND_HZ = 20                    # drive packets per second
RECONNECT_DELAY_S = 1.0
 
# ---------- Camera / markers ----------
CAMERA_INDEX = 0
FLIP_FRAME = True               # KEEP True: this camera image comes in mirrored (markers are not found without it)
ROUTE = [1, 2]                  # stationary markers to visit, in order
WAIT_AT_STOP_S = 1.0            # pause at each parking spot before going to the next
ROBOT_ID = 8                    # the one that drives
MARKER_LOST_GRACE_S = 0.2       # keep the last command this long if a marker flickers out
 
# ---------- Where to park ----------
# Parking spot = an offset from the static marker's centre, in pixels.
# EASIEST: run the script and LEFT-CLICK the video where you want the circle.
# It prints the line to paste here (and moves the circle right away for this run).
TARGET_FRAME = "marker"         # "marker": (forward, right) in the marker's OWN frame, forward = where
                                #           its top points (blue arrow). Survives moving the camera.
                                # "screen": (x right, y down) on screen. Survives rotating the marker.
TARGETS = {                     # marker id -> offset. Add one line per marker you will drive to.
    1: (-95, 0),                # 95 px BEHIND marker 1 (its top points right, so: left of it on screen)
    2: (-95, 0),                # GUESS - click the spot when the route reaches marker 2, then paste
}
ALIGN_HEADING = True            # finish by turning to face the same way as the marker
POS_TOL_PX = 20                 # "arrived" when closer than this
ANGLE_TOL_DEG = 10              # heading tolerance for the final alignment
ROBOT_HEADING_OFFSET_DEG = 0    # if marker 8's top is not the robot's front: degrees clockwise
                                # (on screen) from marker-top to robot-front (90 = marker top points to robot's right)
 
# ---------- Driving (values sent to the robot, -100..100) ----------
DRIVE_SPEED = 45                # max forward speed
MIN_DRIVE_SPEED = 30            # slowest forward speed near the target (motors stall below this)
REVERSE_SPEED = 40
TURN_SPEED = 40                 # spin-in-place speed
STEER_GAIN = 1.0                # steering per degree of heading error while driving
STEER_LIMIT = 40                # max steering while driving
DIST_GAIN = 0.5                 # forward speed per pixel of distance (slows down near the target)
TURN_ENTER_DEG = 30             # heading error above this -> stop and spin to face the target
TURN_EXIT_DEG = 10              # ...and spin until the error is below this
REVERSE_ENABLED = True          # back up if the target is just behind the robot
REVERSE_MAX_DIST_PX = 120       # only reverse when the target is closer than this
REVERSE_ENTER_DEG = 30          # target must be within this angle of straight behind
REVERSE_EXIT_DEG = 50
 
# =====================================================================
 
 
def clamp(v, lo, hi):
    return max(lo, min(hi, v))
 
 
def wrap(a):
    """wrap an angle in radians to -pi..pi"""
    return (a + math.pi) % (2 * math.pi) - math.pi
 
 
# ---------------------------------------------------------------------
# BLE link (runs in its own thread so the camera loop never waits on Bluetooth)
# ---------------------------------------------------------------------
class BleLink(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self._lock = threading.Lock()
        self._cmd = (0, 0)              # (steer, throttle)
        self._stop_evt = threading.Event()
        self.connected = False
 
    def set_command(self, steer, throttle):
        with self._lock:
            self._cmd = (int(clamp(steer, -100, 100)), int(clamp(throttle, -100, 100)))
 
    def _get_command(self):
        with self._lock:
            return self._cmd
 
    def stop(self):
        self.set_command(0, 0)
        time.sleep(0.2)                 # let the stop packet go out
        self._stop_evt.set()
 
    def run(self):
        asyncio.run(self._main())
 
    async def _send(self, client, steer, throttle):
        await client.write_gatt_char(DRIVE_UUID, struct.pack("<bb", steer, throttle), response=False)
 
    async def _main(self):
        while not self._stop_evt.is_set():
            try:
                print("Scanning for", DEVICE_NAME)
                dev = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=SCAN_TIMEOUT_S)
                if dev is None:
                    await asyncio.sleep(RECONNECT_DELAY_S)
                    continue
                async with BleakClient(dev) as client:
                    print("Connected to", DEVICE_NAME)
                    self.connected = True
                    while client.is_connected and not self._stop_evt.is_set():
                        steer, throttle = self._get_command()
                        await self._send(client, steer, throttle)
                        await asyncio.sleep(1.0 / SEND_HZ)
                    try:
                        await self._send(client, 0, 0)
                    except Exception:
                        pass
            except Exception as e:
                print("BLE error:", e)
            finally:
                if self.connected:
                    print("Disconnected")
                self.connected = False
            await asyncio.sleep(RECONNECT_DELAY_S)
 
 
# ---------------------------------------------------------------------
# Marker geometry (image coordinates: x right, y DOWN, angles grow clockwise on screen)
# ---------------------------------------------------------------------
class Marker:
    def __init__(self, corners):
        c = np.asarray(corners, dtype=float).reshape(4, 2)   # TL, TR, BR, BL of the printed marker
        self.corners = c
        self.center = c.mean(axis=0)
        up = (c[0] - c[3]) + (c[1] - c[2])                   # bottom edge -> top edge
        right = (c[1] - c[0]) + (c[2] - c[3])                # left edge -> right edge
        self.heading = math.atan2(up[1], up[0])              # direction the marker's top points to
        self.right = right / (np.linalg.norm(right) + 1e-9)  # unit vector, marker's right side
        self.up = up / (np.linalg.norm(up) + 1e-9)           # unit vector, marker's top (forward)
 
 
def target_point(static, marker_id):
    """Parking spot for this marker (see TARGETS / TARGET_FRAME)."""
    a, b = TARGETS.get(marker_id, (0, 0))
    if TARGET_FRAME == "screen":
        return static.center + np.array([a, b], dtype=float)
    return static.center + a * static.up + b * static.right
 
 
def offset_from_click(static, x, y):
    """Inverse of target_point: clicked pixel -> offset to put in TARGETS."""
    d = np.array([x, y], dtype=float) - static.center
    if TARGET_FRAME == "screen":
        return int(round(d[0])), int(round(d[1]))
    return int(round(float(d @ static.up))), int(round(float(d @ static.right)))
 
 
# ---------------------------------------------------------------------
# Controller: marker positions -> (steer, throttle)
# ---------------------------------------------------------------------
class Follower:
    def __init__(self):
        self.mode = "idle"      # idle | turn | forward | reverse | align | done
        self.turn_dir = 1       # spin direction, chosen once when a turn starts
        self.target = None
        self.dist = 0.0
 
    def reset(self):
        self.mode = "idle"
 
    def update(self, robot, static, static_id):
        self.target = target_point(static, static_id)
 
        robot_heading = robot.heading + math.radians(ROBOT_HEADING_OFFSET_DEG)
        delta = self.target - robot.center
        dist = float(np.linalg.norm(delta))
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
        bearing = math.atan2(delta[1], delta[0])
        err_deg = math.degrees(wrap(bearing - robot_heading))              # >0: target is to the right
        back_err_deg = math.degrees(wrap(bearing - robot_heading - math.pi))  # error if driving backwards
 
        if self.mode == "reverse" and dist < REVERSE_MAX_DIST_PX and abs(back_err_deg) < REVERSE_EXIT_DEG:
            pass                                                           # keep reversing
        elif REVERSE_ENABLED and dist < REVERSE_MAX_DIST_PX and abs(back_err_deg) < REVERSE_ENTER_DEG:
            self.mode = "reverse"
        elif self.mode == "turn" and abs(err_deg) > TURN_EXIT_DEG:
            pass                                                           # keep spinning
        elif abs(err_deg) > TURN_ENTER_DEG:
            self.mode = "turn"
            # choose the spin direction ONCE and keep it until lined up, so it can't
            # flip back and forth when the target is right behind (err ~ +-180)
            self.turn_dir = 1 if err_deg > 0 else -1
        else:
            self.mode = "forward"
 
        if self.mode == "reverse":
            steer = clamp(STEER_GAIN * back_err_deg, -STEER_LIMIT, STEER_LIMIT)
            return steer, -REVERSE_SPEED
        if self.mode == "turn":
            return self.turn_dir * TURN_SPEED, 0
        steer = clamp(STEER_GAIN * err_deg, -STEER_LIMIT, STEER_LIMIT)
        throttle = clamp(DIST_GAIN * dist, MIN_DRIVE_SPEED, DRIVE_SPEED)
        return steer, throttle
 
 
# ---------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------
def draw_overlay(frame, robot, static, static_id, route_text, follower, cmd, link, running):
    if robot is not None:
        c = tuple(int(v) for v in robot.center)
        fwd = robot.heading + math.radians(ROBOT_HEADING_OFFSET_DEG)
        tip = (int(c[0] + 60 * math.cos(fwd)), int(c[1] + 60 * math.sin(fwd)))
        cv2.arrowedLine(frame, c, tip, (0, 255, 0), 2)               # robot front
    if static is not None:
        c = tuple(int(v) for v in static.center)
        tip = (int(c[0] + 60 * math.cos(static.heading)), int(c[1] + 60 * math.sin(static.heading)))
        cv2.arrowedLine(frame, c, tip, (255, 128, 0), 2)
    if static is not None:
        t = tuple(int(v) for v in target_point(static, static_id))
        cv2.circle(frame, t, POS_TOL_PX, (0, 0, 255), 2)             # parking spot
        if robot is not None:
            cv2.line(frame, tuple(int(v) for v in robot.center), t, (0, 0, 255), 1)
    lines = [
        "BLE: " + ("connected" if link.connected else "searching..."),
        route_text,
        "mode: {}{}".format(follower.mode, "" if running else " (PAUSED)"),
        "steer {:+d}  throttle {:+d}".format(int(cmd[0]), int(cmd[1])),
    ]
    if not (robot is not None and static is not None):
        lines.append("need markers {} and {}".format(static_id, ROBOT_ID))
    for i, text in enumerate(lines):
        cv2.putText(frame, text, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
 
 
def main():
    cam = cv2.VideoCapture(CAMERA_INDEX)
    if not cam.isOpened():
        print("Could not open camera", CAMERA_INDEX)
        return
 
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
 
    seen = {"static": None}
    route = {"i": 0, "done_since": None}      # which ROUTE entry we are driving to
 
    def current_id():
        return ROUTE[route["i"]] if route["i"] < len(ROUTE) else None
 
    def go_to(i):
        route["i"] = i
        route["done_since"] = None
        seen["static"] = None
        follower.reset()
        if current_id() is None:
            print("ROUTE FINISHED")
        else:
            print("Driving to marker {} (stop {}/{})".format(current_id(), i + 1, len(ROUTE)))
 
    def on_click(event, x, y, flags, param):
        # left-click = put the parking spot of the CURRENT marker here
        if event == cv2.EVENT_LBUTTONDOWN and seen["static"] is not None and current_id() is not None:
            off = offset_from_click(seen["static"], x, y)
            TARGETS[current_id()] = off
            follower.reset()
            route["done_since"] = None
            print("Parking spot set. Paste into TARGETS (TARGET_FRAME = \"{}\"):".format(TARGET_FRAME))
            print("    {}: {},".format(current_id(), off))
 
    cv2.namedWindow("aruco follow")
    cv2.setMouseCallback("aruco follow", on_click)
 
    link = BleLink()
    link.start()
    follower = Follower()
    running = True
    cmd = (0, 0)
    last_seen = 0.0
    go_to(0)
 
    try:
        while True:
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
 
            static_id = current_id()
            robot = found.get(ROBOT_ID)
            static = found.get(static_id) if static_id is not None else None
            if static is not None:
                seen["static"] = static
            now = time.time()
 
            if static_id is None:
                cmd = (0, 0)                                  # route finished: stay parked
            elif not running:
                cmd = (0, 0)
                follower.reset()
            elif robot is not None and static is not None:
                last_seen = now
                cmd = follower.update(robot, static, static_id)
                # parked here? wait a moment, then go to the next marker
                if follower.mode == "done":
                    if route["done_since"] is None:
                        route["done_since"] = now
                        print("Arrived at marker", static_id)
                    elif now - route["done_since"] >= WAIT_AT_STOP_S:
                        go_to(route["i"] + 1)
                        cmd = (0, 0)
                else:
                    route["done_since"] = None
            elif now - last_seen > MARKER_LOST_GRACE_S:
                cmd = (0, 0)                                  # lost a marker: stop
                follower.reset()
            # else: marker flickered out for a moment - keep the previous command
 
            link.set_command(*cmd)                                                                                        
            if static_id is None                route_text = "route: FINISHED (r = restart)"
            else:
                route_text = "route: marker {} (stop {}/{})".format(static_id, route["i"] + 1, len(ROUTE))
            draw_overlay(frame, robot, static, static_id, route_text, follower, cmd, link, running)
            cv2.imshow("aruco follow", frame)
 
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                running = not running
                print("RUNNING" if running else "PAUSED")
            if key == ord("r"):
                go_to(0)
            if key == ord("n") and current_id() is not None:
                go_to(route["i"] + 1)
    finally:
        link.stop()
        cam.release()
        cv2.destroyAllWindows()
        cv2.waitKey(1)
 
 
if __name__ == "__main__":
    main()
 

