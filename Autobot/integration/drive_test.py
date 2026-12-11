"""
drive_test.py - runs on the LAPTOP, next to mission_control.py (same folder).
Drives the autobot to each place one by one and parks + aligns there. No marbles,
no dispensing: only driving. Uses the same driving code and parking spots
(PLACES / places.json) as mission_control.py, so what works here works in the mission.

    python drive_test.py                       zones A, B, C, then back to the dock
    python drive_test.py "ZONE B" "DRAW 2"     any places, in this order
    python drive_test.py --auto 3              go on by itself 3 s after parking

The autobot just needs main.py running (no "GO", no marbles).

Keys (click the video window first):
    n / enter   go to the next place (after it has parked)
    b           go back to the previous place
    space       pause / resume (robot stops)
    q           quit
    s           SAVE WHERE THE ROBOT IS NOW as the parking spot for this place, then go on
                to the next place (pause with space first, put the robot there by hand, press s)

Set all 6 spots in one go:
    python drive_test.py --setup     (place robot, s, place robot, s, ... 7 times, ends at HOME)
    i j k l     move the parking spot UP / LEFT / DOWN / RIGHT on the screen by NUDGE_PX
                (saved right away; the robot drives to the new spot)
Mouse: LEFT-CLICK = make this the parking spot for the current place (saved to
places.json, mission_control.py uses it too). Park it in the CENTER of each zone.
"""

import argparse
import inspect
import math
import time

import cv2
import numpy as np

import mission_control as mc

DEFAULT_ROUTE = ["ZONE A", "ZONE B", "ZONE C", "LOAD"]
SETUP_ROUTE = ["ZONE A", "ZONE B", "ZONE C", "DRAW 1", "DRAW 2", "DRAW 3", "HOME", "VIA A"]
NUDGE_PX = 15                # how far one i/j/k/l press moves the parking spot (camera pixels)
NUDGE_KEYS = {ord("i"): (0, -1), ord("k"): (0, 1), ord("j"): (-1, 0), ord("l"): (1, 0)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("places", nargs="*", help="places to visit, e.g. \"ZONE A\" \"DRAW 1\"")
    ap.add_argument("--setup", action="store_true",
                    help="all places (zones A-C, DRAW 1-3, HOME, waypoint VIA A), starts paused: place the robot, press s")
    ap.add_argument("--camera", type=int, default=None,
                    help="camera number (default: CAMERA_INDEX in mission_control.py)")
    ap.add_argument("--auto", type=float, default=None,
                    help="seconds to wait after parking, then go on by itself")
    args = ap.parse_args()
    if args.camera is not None:
        mc.CAMERA_INDEX = args.camera

    mc.load_places()
    route = args.places or (SETUP_ROUTE if args.setup else DEFAULT_ROUTE)
    for p in route:
        if p not in mc.PLACES:
            raise SystemExit("unknown place %r. Known: %s" % (p, ", ".join(mc.PLACES)))
    print("Route:", " -> ".join(route))

    radio = mc.Radio()
    radio.start()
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
    fps_n, fps_t = 0, time.time()
    view = {"scale": 1.0}
    clicked = {"marker": None}

    def on_click(event, x, y, flags, param):
        x, y = x / view["scale"], y / view["scale"]
        m = clicked["marker"]
        if event == cv2.EVENT_LBUTTONDOWN and m is not None and i < len(route):
            name, _ = mc.spot_of(route[i])
            d = np.array([x, y], dtype=float) - m.center
            fwd, right = int(round(float(d @ m.up))), int(round(float(d @ m.right)))
            mc.PLACES[name] = (mc.PLACES[name][0], fwd, right)
            mc.save_place(name)
            follower.reset()
            print('Spot for %s saved: "%s": (%d, %d, %d),' % ((name, name) + mc.PLACES[name]))

    cv2.namedWindow("drive test")
    cv2.setMouseCallback("drive test", on_click)

    try:
        while True:
            fps_n += 1
            if time.time() - fps_t >= 2.0:
                print("camera: %.1f frames/s" % (fps_n / (time.time() - fps_t)))
                fps_n, fps_t = 0, time.time()

            ret, frame = cam.read()
            if not ret:
                print("camera read failed")
                break
            if mc.FLIP_FRAME:
                frame = cv2.flip(frame, 1)
            corners, ids, _ = mc.find_markers(detector, frame)
            found = {}
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                for c, mid in zip(corners, ids.flatten()):
                    found[int(mid)] = mc.Marker(c)

            now = time.time()
            place = route[i] if i < len(route) else None
            name, spot = mc.spot_of(place) if place else (None, None)
            robot = found.get(mc.ROBOT_ID)
            follower.seen = found
            for wname in (mc.waypoint_names() if hasattr(mc, "waypoint_names") else []):
                follower.via_point(wname)              # remember where waypoint tags are
            marker = found.get(spot[0]) if spot else None
            clicked["marker"] = marker

            if not running or place is None:
                cmd = (0, 0)
                follower.reset()
            elif robot is not None and marker is not None:
                last_seen = now
                follower.aim_place = place                 # the real column (one shared spot)
                if wants_place:
                    cmd = follower.update(robot, marker, spot[1], spot[2], name)
                else:
                    cmd = follower.update(robot, marker, spot[1], spot[2])
                if follower.mode == "done":
                    cmd = (0, 0)
                    parked_since = parked_since or now
                    if parked_at is None and now - parked_since >= mc.ARRIVE_HOLD_S:
                        parked_at = now
                        goal_h = mc.park_heading(marker) if hasattr(mc, "park_heading") else marker.heading
                        err = math.degrees(mc.wrap(goal_h - mc.robot_heading(robot)))
                        print("PARKED at %s: %.0f px from the spot, heading off by %.0f deg. "
                              "Press n for the next place." % (place, follower.dist, err))
                else:
                    parked_since = None
                    if parked_at is not None and follower.mode != "align":
                        parked_at = None          # pushed off / clicked a new spot: drive again
            elif now - last_seen > mc.MARKER_LOST_GRACE_S:
                cmd = (0, 0)                      # robot or place marker not seen: stand still

            if (args.auto is not None and parked_at is not None
                    and now - parked_at >= args.auto and place is not None):
                i += 1
                parked_since = parked_at = None
                follower.reset()
                print("next:", route[i] if i < len(route) else "done")

            radio.drive(*cmd)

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
            status = "PARKED - press n" if parked_at else follower.mode
            lines = [
                "autobot: %s" % ("connected" if radio.auto_connected else "searching..."),
                "place %d/%d: %s   %s%s" % (min(i + 1, len(route)), len(route), place or "DONE",
                                           status, "" if running else "  PAUSED"),
                "leg %s  steer %+d  throttle %+d   dist %.0f px" % (
                    ("via " + follower.via[0]) if getattr(follower, "via", None)
                    else (getattr(follower, "leg", None) or "-"), cmd[0], cmd[1], follower.dist),
                "robot (8): %s   place marker (%s): %s" % (
                    "seen" if robot is not None else "NOT SEEN",
                    spot[0] if spot else "-", "seen" if marker is not None else "NOT SEEN"),
            ]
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
            if key in (ord("n"), 13, 10) and place is not None:
                i += 1
                parked_since = parked_at = None
                follower.reset()
                print("next:", route[i] if i < len(route) else "done")
            if (key == ord("s") and place is not None and robot is not None
                    and mc.PLACES[mc.spot_of(place)[0]][0] == -1):
                # a waypoint: just a point on the screen, no tag needed
                pname = mc.spot_of(place)[0]
                x, y = int(round(float(robot.center[0]))), int(round(float(robot.center[1])))
                mc.PLACES[pname] = (-1, x, y)
                mc.save_place(pname)
                print('SAVED waypoint %s: "%s": (-1, %d, %d),' % (pname, pname, x, y))
                i += 1
                print(">>> NEXT: put the robot on the spot for %s, then press s" % route[i]
                      if i < len(route) else ">>> ALL SPOTS SAVED. Press q.")
            elif key == ord("s") and place is not None:
                if robot is None or marker is None:
                    print("can't save: the camera must see BOTH the robot (8) and the place marker"
                          " (%s) - move the robot so it doesn't cover the tag" % (spot[0] if spot else "-"))
                else:
                    d = robot.center - marker.center
                    pname, _ = mc.spot_of(place)
                    mid = mc.PLACES[pname][0]
                    fwd, right = int(round(float(d @ marker.up))), int(round(float(d @ marker.right)))
                    mc.PLACES[pname] = (mid, fwd, right)
                    mc.save_place(pname)
                    if pname in ("HOME", "LOAD"):         # same dock: keep the two in step
                        other = "LOAD" if pname == "HOME" else "HOME"
                        if other in mc.PLACES and mc.PLACES[other][0] == mid:
                            mc.PLACES[other] = (mid, fwd, right)
                            mc.save_place(other)
                    follower.reset()
                    parked_since = parked_at = None
                    print('SAVED the robot\'s position for %s: "%s": (%d, %d, %d),'
                          % (pname, pname, mid, fwd, right))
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
                pname, _ = mc.spot_of(place)
                mid, fwd, right = mc.PLACES[pname]
                fwd = int(round(fwd + float(d @ marker.up)))
                right = int(round(right + float(d @ marker.right)))
                mc.PLACES[pname] = (mid, fwd, right)
                mc.save_place(pname)
                follower.reset()
                parked_since = parked_at = None
                print('Spot for %s moved: "%s": (%d, %d, %d),' % (pname, pname, mid, fwd, right))
            elif key in NUDGE_KEYS:
                print("can't move the spot: the place marker isn't seen right now")
            if key == ord("b") and i > 0:
                i -= 1
                parked_since = parked_at = None
                follower.reset()
                print("back to:", route[i])
    finally:
        radio.stop()
        cam.release()
        cv2.destroyAllWindows()
        cv2.waitKey(1)


if __name__ == "__main__":
    main()