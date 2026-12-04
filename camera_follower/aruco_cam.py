# aruco_follow.py - runs on the LAPTOP (Python 3.9+)
#
#   pip install opencv-python bleak numpy
#
# Tracks two ArUco markers (DICT_4X4_50) with the webcam:
#   marker 7 = stationary, marker 8 = the robot.
# The robot is driven over Bluetooth LE (robot.py on the ESP32) until it is parked
# SIDE BY SIDE with marker 7 (next to it, facing the same direction).
#
# Keys (click the video window first):  q = quit   space = pause / resume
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
FLIP_FRAME = True               # same as your old code; set False if the image is not mirrored
STATIC_ID = 7                   # stays where it is
ROBOT_ID = 8                    # the one that drives
MARKER_LOST_GRACE_S = 0.2       # keep the last command this long if a marker flickers out

# ---------- Where to park ----------
TARGET_SIDE = "right"           # park on the "right" or "left" of marker 7 (in marker 7's own frame)
SIDE_DISTANCE_PX = 150          # centre-to-centre distance in pixels when side by side
ALIGN_HEADING = True            # finish by turning to face the same way as marker 7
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


# ---------------------------------------------------------------------
# Controller: marker positions -> (steer, throttle)
# ---------------------------------------------------------------------
class Follower:
    def __init__(self):
        self.mode = "idle"      # idle | turn | forward | reverse | align | done
        self.target = None
        self.dist = 0.0

    def reset(self):
        self.mode = "idle"

    def update(self, robot, static):
        side = 1.0 if TARGET_SIDE == "right" else -1.0
        self.target = static.center + side * SIDE_DISTANCE_PX * static.right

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


# ---------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------
def draw_overlay(frame, robot, static, follower, cmd, link, running):
    if robot is not None:
        c = tuple(int(v) for v in robot.center)
        fwd = robot.heading + math.radians(ROBOT_HEADING_OFFSET_DEG)
        tip = (int(c[0] + 60 * math.cos(fwd)), int(c[1] + 60 * math.sin(fwd)))
        cv2.arrowedLine(frame, c, tip, (0, 255, 0), 2)               # robot front
    if static is not None:
        c = tuple(int(v) for v in static.center)
        tip = (int(c[0] + 60 * math.cos(static.heading)), int(c[1] + 60 * math.sin(static.heading)))
        cv2.arrowedLine(frame, c, tip, (255, 128, 0), 2)
    if robot is not None and static is not None and follower.target is not None:
        t = tuple(int(v) for v in follower.target)
        cv2.circle(frame, t, POS_TOL_PX, (0, 0, 255), 2)             # parking spot
        cv2.line(frame, tuple(int(v) for v in robot.center), t, (0, 0, 255), 1)
    lines = [
        "BLE: " + ("connected" if link.connected else "searching..."),
        "mode: {}{}".format(follower.mode, "" if running else " (PAUSED)"),
        "steer {:+d}  throttle {:+d}".format(int(cmd[0]), int(cmd[1])),
    ]
    if not (robot is not None and static is not None):
        lines.append("need markers {} and {}".format(STATIC_ID, ROBOT_ID))
    for i, text in enumerate(lines):
        cv2.putText(frame, text, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)


def main():
    cam = cv2.VideoCapture(CAMERA_INDEX)
    if not cam.isOpened():
        print("Could not open camera", CAMERA_INDEX)
        return

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())

    link = BleLink()
    link.start()
    follower = Follower()
    running = True
    cmd = (0, 0)
    last_seen = 0.0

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

            robot = found.get(ROBOT_ID)
            static = found.get(STATIC_ID)
            now = time.time()

            if not running:
                cmd = (0, 0)
                follower.reset()
            elif robot is not None and static is not None:
                last_seen = now
                cmd = follower.update(robot, static)
            elif now - last_seen > MARKER_LOST_GRACE_S:
                cmd = (0, 0)                                  # lost a marker: stop
                follower.reset()
            # else: marker flickered out for a moment - keep the previous command

            link.set_command(*cmd)
            draw_overlay(frame, robot, static, follower, cmd, link, running)
            cv2.imshow("aruco follow", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                running = not running
                print("RUNNING" if running else "PAUSED")
    finally:
        link.stop()
        cam.release()
        cv2.destroyAllWindows()
        cv2.waitKey(1)


if __name__ == "__main__":
    main()
