"""
mqtt_drive_test_with_dispensing.py - runs on the LAPTOP, next to mission_control.py (same folder).
Dispense test that gets the ZONE COLORS OVER MQTT, like the real mission.

How the colors travel:  MQTT broker (ME35/zones, default 10.5.9.77) -> THIS laptop (mosquitto_sub)
                        -> Bluetooth "Z rgb" -> the autobot (main.py, MQTT_ENABLED = False: the
                        ESP32 can't run Wi-Fi and Bluetooth together).
Needs mosquitto_sub on the laptop (the mosquitto install folder on PATH).

    python mqtt_drive_test_with_dispensing.py              colors from MQTT (waits for them)
    python mqtt_drive_test_with_dispensing.py --zones rkg  colors typed here (no MQTT needed;
                                                           sent to the autobot as "Z rkg")
    python mqtt_drive_test_with_dispensing.py --goal other.jpg   another goal picture
    python mqtt_drive_test_with_dispensing.py --no-draw    zones A, B, C only (no drawing zone)
    python mqtt_drive_test_with_dispensing.py "ZONE B"     only some stops (no drawing marbles)
    python mqtt_drive_test_with_dispensing.py --drive-only only drive, NO marbles, NO "g"
    python mqtt_drive_test_with_dispensing.py --setup      save the parking spots (see below)

DISPENSE TEST: the program waits until the zone colors are known (the video shows "zones: ?"
until then). It prints the order to LOAD the marbles. Load them, click the video window,
press g: the autobot spins its dispenser to load them and answers READY, then the laptop
drives to the DRAWING chutes first (goal.jpg: parks once at DRAW 2, the autobot tilts itself
to column 1 / 3 with chutes.py), then back to the LOADING ZONE (reload, press g), then zone A, B, C, one marble at each stop (it does not check
colors: first in = first out), then back HOME. At HOME the autobot says "D" and drawing.jpg is saved.

Keys (click the video window first):
    g           marbles are loaded: start (dispense test); needs the zone colors first
    n / enter   go to the next place (after it has parked); dispense test: skip this stop
    b           go back to the previous place (--drive-only)
    space       pause / resume (robot stops)
    q           quit
    s           --setup: SAVE WHERE THE ROBOT IS NOW as the parking spot, then go on
    i j k l     move the parking spot UP / LEFT / DOWN / RIGHT by NUDGE_PX (saved right away)
Mouse: LEFT-CLICK = make this the parking spot for the current place (saved to places.json).
"""

import argparse
import inspect
import json
import math
import queue
import subprocess
import threading
import time

import cv2
import numpy as np

import mission_control as mc
from mqtt_test_laptop import ZONE_TOPIC, find_tool

BROKER_IP = "10.5.9.77"      # the MQTT broker this script listens to (--broker overrides)
COLOR_LETTER = {"red": "r", "green": "g", "blue": "b", "black": "k", "white": "w"}


def parse_zones(text):
    """MQTT message -> "rkg" (zone A, B, C) or None. Same formats as the autobot's parser:
    {"A": "red", "B": "black", "C": "green"}, ["red", ...], red,black,green, A:red B:..., rkg."""
    text = text.strip()

    def letter(v):
        v = str(v).strip().strip("\"'[]{}").lower()
        return v if v in mc.NAME else COLOR_LETTER.get(v)

    try:
        data = json.loads(text)
        if isinstance(data, dict):
            got = {str(k).strip().upper()[-1:]: letter(v) for k, v in data.items()}
            return "".join(got[z] for z in "ABC") if all(got.get(z) for z in "ABC") else None
        if isinstance(data, list):
            text = ",".join(str(x) for x in data)
    except ValueError:
        pass
    words = text.replace(":", " ").replace(",", " ").replace(";", " ").split()
    pairs, order, i = {}, [], 0
    while i < len(words):
        w = words[i].strip("\"'[]{}")
        if w.upper() in ("A", "B", "C") and i + 1 < len(words) and letter(words[i + 1]):
            pairs[w.upper()] = letter(words[i + 1])
            i += 2
            continue
        if letter(w):
            order.append(letter(w))
        i += 1
    if len(pairs) == 3:
        return "".join(pairs[z] for z in "ABC")
    if not order and len(words) == 1 and len(words[0]) == 3:
        order = [c for c in words[0].lower() if c in mc.NAME]
    return "".join(order) if len(order) == 3 else None


def listen_mqtt(broker, port, out, stop):
    """Thread: mosquitto_sub on ME35/zones; every readable message -> out (a queue of "rkg")."""
    sub = find_tool("mosquitto_sub")
    while not stop.is_set():
        proc = subprocess.Popen([sub, "-h", broker, "-p", str(port), "-t", ZONE_TOPIC],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        print("MQTT: listening on %s (broker %s:%d)" % (ZONE_TOPIC, broker, port))
        for line in proc.stdout:
            line = line.strip()
            if not line:
                continue
            zones = parse_zones(line)
            print("MQTT message received:", line)
            if zones:
                print("MQTT decoded zones: " + " ".join(
                    "%s=%s" % (z, mc.NAME[c]) for z, c in zip("ABC", zones)))
                out.put(zones)
            else:
                print("MQTT: could not read zone colors from:", line)
            if stop.is_set():
                break
        proc.terminate()
        if not stop.is_set():
            print("MQTT: mosquitto_sub stopped (is the broker running?), retrying in 3 s")
            time.sleep(3)

DEFAULT_ROUTE = ["ZONE A", "ZONE B", "ZONE C", "HOME"]
SETUP_ROUTE = ["ZONE A", "ZONE B", "ZONE C", "DRAW 1", "DRAW 2", "DRAW 3", "HOME", "VIA A"]
NUDGE_PX = 15                # how far one i/j/k/l press moves the parking spot (camera pixels)
NUDGE_KEYS = {ord("i"): (0, -1), ord("k"): (0, 1), ord("j"): (-1, 0), ord("l"): (1, 0)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("places", nargs="*", help="places to visit, e.g. \"ZONE A\" \"DRAW 1\"")
    ap.add_argument("--setup", action="store_true",
                    help="all places (zones A-C, DRAW 1-3, HOME, waypoint VIA A), starts paused: place the robot, press s")
    ap.add_argument("--drive-only", action="store_true",
                    help="only drive to the places: no marbles, waits for nothing (old behavior)")
    ap.add_argument("--zones", default=None,
                    help="zone colors A,B,C as letters (r g b k w). Default: wait for them over MQTT")
    ap.add_argument("--goal", default="goal.jpg",
                    help="goal picture for the DRAWING zone (default goal.jpg): drops its marbles in the "
                         "chutes (DRAW 1-3) before the zones")
    ap.add_argument("--no-draw", action="store_true", help="skip the drawing zone: zones A, B, C only")
    ap.add_argument("--broker", default=BROKER_IP, help="MQTT broker address (default: %s)" % BROKER_IP)
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--camera", type=int, default=None,
                    help="camera number (default: CAMERA_INDEX in mission_control.py)")
    ap.add_argument("--auto", type=float, default=None,
                    help="seconds to wait after parking, then go on by itself (--drive-only)")
    args = ap.parse_args()
    if args.camera is not None:
        mc.CAMERA_INDEX = args.camera
    args.dispense = not (args.drive_only or args.setup)   # dispensing is the default
    if args.zones and (len(args.zones) != 3 or any(c not in "rgbkw" for c in args.zones)):
        raise SystemExit("--zones must be 3 letters from r g b k w, e.g. --zones rkg")

    mc.load_places()
    route = args.places or (SETUP_ROUTE if args.setup else DEFAULT_ROUTE)
    order = []                            # drawing marbles [(color name, row, col)] in load order
    if args.dispense and not args.places and not args.no_draw:
        try:
            order, route = mc.make_plan(args.goal)     # DRAW stops + zones + HOME, like the mission
            first_zone = next((k for k, p in enumerate(route) if p.startswith("ZONE")), None)
            if first_zone and any(p.startswith("DRAW") for p in route[:first_zone]):
                route.insert(first_zone, "LOAD")       # back to the loading zone: reload, press g
        except Exception as e:
            print("No drawing zone (could not read %s: %s). Zones only; --no-draw hides this." % (args.goal, e))
            order = []
    for p in route:
        if p not in mc.PLACES:
            raise SystemExit("unknown place %r. Known: %s" % (p, ", ".join(mc.PLACES)))
    print("Route:", " -> ".join(route))

    radio = mc.Radio()
    # Dispense test: the same Mission class as mission_control.py (drawing marbles from the goal picture).
    # Zone colors: --zones, or they arrive from the autobot ("Z rgb", it got them by MQTT).
    mission = mc.Mission(radio, order, route, args.zones) if args.dispense else None
    announced = None                      # zones string the load order was printed for

    def announce_zones():
        nonlocal announced
        z = mission.zones if mission else None
        if not z or len(z) != 3 or z == announced or any(c not in mc.NAME for c in z):
            return
        announced = z
        names = dict(zip("ABC", z))
        draw = iter(order)
        phases = [[]]                     # route order = loading order (first in = first out)
        for p in route:
            if p == "LOAD":
                phases.append([])         # back at the loading zone: load the next batch
            elif p.startswith("DRAW"):
                n = next(draw, None)
                if n:
                    phases[-1].append("%s (drawing column %s, row %s)" % (n[0], n[2], n[1]))
            elif p.startswith("ZONE"):
                phases[-1].append("%s (zone %s)" % (mc.NAME[names[p.split()[-1]]], p.split()[-1]))
        print("")
        print("=" * 52)
        print(" DISPENSE TEST: zone A %s, zone B %s, zone C %s" % tuple(mc.NAME[c].upper() for c in z))
        for k, seq in enumerate(phases):
            if len(phases) > 1:
                print(" LOAD NOW, then press g:" if k == 0 else
                      " THEN, back at the LOADING ZONE, reload these and press g again:")
            else:
                print(" LOAD THE MARBLES IN THIS ORDER (first in = first out):")
            for j, text in enumerate(seq, 1):
                print("  %2d. %s" % (j, text))
        print(" Extra marbles behind them are fine.")
        print("=" * 52)
        print("")

    if mission and not args.zones:
        print("Waiting for the zone colors: publish to %s on the broker..." % ZONE_TOPIC)
    radio.start()
    mqtt_in, mqtt_stop = queue.Queue(), threading.Event()
    if mission and not args.zones:
        threading.Thread(target=listen_mqtt, args=(args.broker, args.port, mqtt_in, mqtt_stop),
                         daemon=True).start()
    def park(m):
        """Tell the autobot we are at the stop ("A <place>"). If the NEXT stop is the same
        drawing column, say KEEP first: the autobot stays tilted for it (no turning back to
        square and tilting again between the marbles of one column)."""
        nxt = route[m.i + 1] if m.i + 1 < len(route) else None
        if m.place and m.place.startswith("DRAW") and nxt == m.place:
            radio.send("KEEP")
        m.parked()

    cam = mc.open_camera()
    if cam is None:
        return
    detector = mc.make_detector()
    follower = mc.Follower()
    # The newer Follower (L-shaped drive to the DRAW chutes) wants the place name too.
    wants_place = len(inspect.signature(follower.update).parameters) >= 5
    print("Follower:", "L-shaped legs %s" % (getattr(mc, "LEG_ORDER", getattr(mc, "STRAIGHT_PLACES", ())),)
          if wants_place else "straight to the spot")

    i = 0
    running = not args.setup              # --setup starts paused: nothing drives
    if args.setup:
        print("SETUP: put the robot on the spot for %s, then press s (space = let it drive)" % route[0])
    parked_since = None      # follower said "done" since this time
    parked_at = None         # announced as parked at this time
    last_seen = 0.0
    cmd = (0, 0)
    was_connected = False
    fps_n, fps_t = 0, time.time()
    view = {"scale": 1.0}
    clicked = {"marker": None, "name": None}

    def on_click(event, x, y, flags, param):
        x, y = x / view["scale"], y / view["scale"]
        m, cname = clicked["marker"], clicked["name"]
        if event == cv2.EVENT_LBUTTONDOWN and m is not None and cname:
            d = np.array([x, y], dtype=float) - m.center
            fwd, right = int(round(float(d @ m.up))), int(round(float(d @ m.right)))
            mc.PLACES[cname] = (mc.PLACES[cname][0], fwd, right)
            mc.save_place(cname)
            follower.reset()
            print('Spot for %s saved: "%s": (%d, %d, %d),' % ((cname, cname) + mc.PLACES[cname]))

    cv2.namedWindow("drive test")
    cv2.setMouseCallback("drive test", on_click)

    try:
        while True:
            fps_n += 1
            if time.time() - fps_t >= 2.0:
                print("camera: %.1f frames/s" % (fps_n / (time.time() - fps_t)))
                fps_n, fps_t = 0, time.time()

            # ---- Bluetooth events ----
            if mission:
                if radio.auto_connected and not was_connected:
                    if mission.state == "load":
                        # forget the board's last run first: otherwise a board that is still
                        # "loaded" from before answers our drawing list with READY and the
                        # robot would start driving without g
                        radio.send("NEW")
                    mission.on_connect()
                was_connected = radio.auto_connected
                while not radio.auto_in.empty():
                    text = radio.auto_in.get()
                    was_at = mission.place
                    mission.on_status(text)
                    follower.reset()
                    if text.startswith("OK ") and was_at == "LOAD" and mission.state == "drive":
                        # parked at the loading zone: stand still until the marbles are reloaded
                        mission.set_state("load", "reload the marbles, then press g")
                        print(">>> AT THE LOADING ZONE: reload the zone marbles, then press g")
                    elif (text.startswith("OK ") and mission.state == "drive" and mission.place
                          and mission.place == was_at and mission.place.startswith("DRAW")):
                        # same drawing column again: the robot stays put (tilted), no driving
                        park(mission)
                while not mqtt_in.empty():                  # zone colors from MQTT (laptop side)
                    z = mqtt_in.get()
                    if mission.state == "load" and z != mission.zones:
                        mission.zones = z
                        radio.send("Z " + z)                # the autobot needs them too
                announce_zones()

            ret, frame = cam.read()
            if not ret:
                print("camera read failed")
                break
            if mc.FLIP_FRAME:
                frame = cv2.flip(frame, 1)
            clean = frame.copy()
            corners, ids, _ = mc.find_markers(detector, frame)
            found = {}
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                for c, mid in zip(corners, ids.flatten()):
                    found[int(mid)] = mc.Marker(c)

            now = time.time()
            if mission:
                place = mission.place                    # the stop it is working on
                drive_place = mission.target_place()     # where to drive now (None = stand still)
            else:
                place = route[i] if i < len(route) else None
                drive_place = place
            spot_place = drive_place or place
            name, spot = mc.spot_of(spot_place) if spot_place else (None, None)
            robot = found.get(mc.ROBOT_ID)
            follower.seen = found
            for wname in (mc.waypoint_names() if hasattr(mc, "waypoint_names") else []):
                follower.via_point(wname)              # remember where waypoint tags are
            marker = found.get(spot[0]) if spot else None
            clicked["marker"], clicked["name"] = (marker, name) if marker is not None else (None, None)

            if not running or drive_place is None:
                cmd = (0, 0)
                follower.reset()
                if mission:
                    mission.arrive_since = None
            elif robot is not None and marker is not None:
                last_seen = now
                follower.aim_place = drive_place               # the real column (one shared spot)
                if wants_place:
                    cmd = follower.update(robot, marker, spot[1], spot[2], name)
                else:
                    cmd = follower.update(robot, marker, spot[1], spot[2])
                if follower.mode == "done":
                    cmd = (0, 0)
                    if mission:
                        mission.arrive_since = mission.arrive_since or now
                        if now - mission.arrive_since >= mc.ARRIVE_HOLD_S:
                            park(mission)                      # tells the autobot "A <place>"
                            follower.reset()
                    else:
                        parked_since = parked_since or now
                        if parked_at is None and now - parked_since >= mc.ARRIVE_HOLD_S:
                            parked_at = now
                            goal_h = mc.park_heading(marker) if hasattr(mc, "park_heading") else marker.heading
                            err = math.degrees(mc.wrap(goal_h - mc.robot_heading(robot)))
                            print("PARKED at %s: %.0f px from the spot, heading off by %.0f deg. "
                                  "Press n for the next place." % (place, follower.dist, err))
                else:
                    if mission:
                        mission.arrive_since = None
                    else:
                        parked_since = None
                        if parked_at is not None and follower.mode != "align":
                            parked_at = None          # pushed off / clicked a new spot: drive again
            elif now - last_seen > mc.MARKER_LOST_GRACE_S:
                cmd = (0, 0)                          # robot or place marker not seen: stand still

            if (args.auto is not None and not mission and parked_at is not None
                    and now - parked_at >= args.auto and place is not None):
                i += 1
                parked_since = parked_at = None
                follower.reset()
                print("next:", route[i] if i < len(route) else "done")

            radio.drive(*cmd)

            if mission and mission.want_photo:
                cv2.imwrite(mc.PHOTO_FILE, clean)
                print("saved", mc.PHOTO_FILE)
                mission.want_photo = False

            # ---- picture ----
            if robot is not None:
                c = tuple(int(v) for v in robot.center)
                h = mc.robot_heading(robot)
                cv2.arrowedLine(frame, c, (int(c[0] + 60 * math.cos(h)), int(c[1] + 60 * math.sin(h))),
                                (0, 255, 0), 2)
            if marker is not None:
                c = tuple(int(v) for v in marker.center)
                cv2.arrowedLine(frame, c, (int(c[0] + 60 * math.cos(marker.heading)),
                                           int(c[1] + 60 * math.sin(marker.heading))), (255, 128, 0), 2)
                p = marker.center + spot[1] * marker.up + spot[2] * marker.right
                t = tuple(int(v) for v in p)
                cv2.circle(frame, t, mc.pos_tol(name) if hasattr(mc, "pos_tol") else mc.POS_TOL_PX,
                           (0, 0, 255), 2)
                if robot is not None:
                    rc = tuple(int(v) for v in robot.center)
                    corner = getattr(follower, "corner", None)
                    if corner is not None:
                        corner = tuple(int(v) for v in corner)   # the L: first leg, then in
                        cv2.line(frame, rc, corner, (0, 0, 255), 1)
                        cv2.line(frame, corner, t, (0, 0, 255), 1)
                        cv2.circle(frame, corner, 6, (0, 0, 255), -1)
                    else:
                        cv2.line(frame, rc, t, (0, 0, 255), 1)
            for wname in (mc.waypoint_names() if hasattr(mc, "waypoint_names") else []):
                pt = follower.via_point(wname)         # waypoints: small yellow circles
                if pt is not None:
                    cv2.circle(frame, (int(pt[0]), int(pt[1])), mc.VIA_TOL_PX, (0, 255, 255), 1)
                    cv2.putText(frame, wname, (int(pt[0]) + 8, int(pt[1]) - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            if mission:
                status = "%s (%s)" % (mission.state.upper(), follower.mode)
                stop_no = min(mission.i + 1, len(route))
            else:
                status = "PARKED - press n" if parked_at else follower.mode
                stop_no = min(i + 1, len(route))
            lines = [
                "autobot: %s" % ("connected" if radio.auto_connected else "searching..."),
                "place %d/%d: %s   %s%s" % (stop_no, len(route), place or "DONE",
                                           status, "" if running else "  PAUSED"),
                "leg %s  steer %+d  throttle %+d   dist %.0f px" % (
                    ("via " + follower.via[0]) if getattr(follower, "via", None)
                    else (getattr(follower, "leg", None) or "-"), cmd[0], cmd[1], follower.dist),
                "robot (8): %s   place marker (%s): %s" % (
                    "seen" if robot is not None else "NOT SEEN",
                    spot[0] if spot else "-", "seen" if marker is not None else "NOT SEEN"),
            ]
            if mission:
                lines.append("still to dispense: %s   zones: %s%s" % (
                    mission.queue or "-", mission.zones or "?",
                    "" if mission.zones else "  (waiting for MQTT)"))
                if mission.state == "load":
                    lines.append("load the marbles in the printed order, then press g"
                                 if mission.zones else "waiting for the zone colors (MQTT)...")
                    if mission.place and mission.i > 0:
                        lines.append("AT THE LOADING ZONE: reload the zone marbles, then press g")
                if mission.state == "done":
                    lines.append("ALL DONE. Press q.")
                if mission.note:
                    lines.append(mission.note)
            for k, text in enumerate(lines):
                cv2.putText(frame, text, (10, 24 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                            (0, 255, 255), 2)
            hgt, wid = frame.shape[:2]
            view["scale"] = min(1.0, mc.SHOW_WIDTH / float(wid)) if mc.SHOW_WIDTH else 1.0
            if view["scale"] < 1.0:
                frame = cv2.resize(frame, None, fx=view["scale"], fy=view["scale"],
                                   interpolation=cv2.INTER_AREA)
            cv2.imshow("drive test", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                running = not running
                print("RUNNING" if running else "PAUSED")
            if key == ord("g") and mission:
                if not mission.zones:
                    print("g ignored: the zone colors haven't arrived yet (MQTT) - or use --zones rkg")
                elif mission.state == "load":
                    if mission.i == 0:
                        radio.send("NEW")         # fresh run: forget an earlier run's progress
                    mission.go_pressed()          # (at the loading zone: just spin to reload)
            if key in (ord("n"), 13, 10) and place is not None:
                if mission:
                    print("skipping", place)
                    mission.i += 1
                    mission.set_state("drive" if mission.place else "done")
                    follower.reset()
                else:
                    i += 1
                    parked_since = parked_at = None
                    follower.reset()
                    print("next:", route[i] if i < len(route) else "done")
            if key == ord("s") and mission:
                print("s (save the robot's position) is for --setup. Here use the mouse or i j k l.")
            elif key == ord("s") and place is not None and robot is not None and spot[0] == -1:
                # a waypoint: just a point on the screen, no tag needed
                x, y = int(round(float(robot.center[0]))), int(round(float(robot.center[1])))
                mc.PLACES[name] = (-1, x, y)
                mc.save_place(name)
                print('SAVED waypoint %s: "%s": (-1, %d, %d),' % (name, name, x, y))
                i += 1
                print(">>> NEXT: put the robot on the spot for %s, then press s" % route[i]
                      if i < len(route) else ">>> ALL SPOTS SAVED. Press q.")
            elif key == ord("s") and place is not None:
                if robot is None or marker is None:
                    print("can't save: the camera must see BOTH the robot (8) and the place marker"
                          " (%s) - move the robot so it doesn't cover the tag" % (spot[0] if spot else "-"))
                else:
                    d = robot.center - marker.center
                    mid = mc.PLACES[name][0]
                    fwd, right = int(round(float(d @ marker.up))), int(round(float(d @ marker.right)))
                    mc.PLACES[name] = (mid, fwd, right)
                    mc.save_place(name)
                    if name in ("HOME", "LOAD"):         # same dock: keep the two in step
                        other = "LOAD" if name == "HOME" else "HOME"
                        if other in mc.PLACES and mc.PLACES[other][0] == mid:
                            mc.PLACES[other] = (mid, fwd, right)
                            mc.save_place(other)
                    follower.reset()
                    parked_since = parked_at = None
                    print('SAVED the robot\'s position for %s: "%s": (%d, %d, %d),'
                          % (name, name, mid, fwd, right))
                    i += 1                                  # straight on to the next place
                    if i < len(route):
                        print(">>> NEXT: put the robot on the spot for %s, then press s" % route[i])
                    else:
                        print(">>> ALL SPOTS SAVED to places.json. Press q, then run without"
                              " --setup to watch it drive to them.")
            if key in NUDGE_KEYS and place is not None and marker is not None:
                # screen direction -> the marker's own forward/right, so it works however
                # the marker is turned
                d = np.array(NUDGE_KEYS[key], dtype=float) * NUDGE_PX
                mid, fwd, right = mc.PLACES[name]
                fwd = int(round(fwd + float(d @ marker.up)))
                right = int(round(right + float(d @ marker.right)))
                mc.PLACES[name] = (mid, fwd, right)
                mc.save_place(name)
                follower.reset()
                parked_since = parked_at = None
                if mission:
                    mission.arrive_since = None
                print('Spot for %s moved: "%s": (%d, %d, %d),' % (name, name, mid, fwd, right))
            elif key in NUDGE_KEYS:
                print("can't move the spot: the place marker isn't seen right now")
            if key == ord("b") and i > 0 and not mission:
                i -= 1
                parked_since = parked_at = None
                follower.reset()
                print("back to:", route[i])
    finally:
        mqtt_stop.set()
        radio.stop()
        cam.release()
        cv2.destroyAllWindows()
        cv2.waitKey(1)


if __name__ == "__main__":
    main()