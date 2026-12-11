# mission.py - runs on the AUTOBOT ESP32 (MicroPython). No hardware code in here,
# so the same file can be tested on a laptop.
#
# FLOW (2026-12-08): the autobot is loaded with ALL its marbles at the Loading Dock,
# in the load order the laptop prints. The LAPTOP decides where to drive (its route) and
# the AUTOBOT decides which color belongs at each stop, checks the marble with the OpenMV
# cam and only dispenses the right one. A wrong marble is thrown out sideways: the laptop
# turns the robot REJECT_TURN_DEG (90) to the right with the overhead camera, the robot
# dispenses it, the laptop turns it back to the parked heading, and the robot checks the
# next marble. After the right marble is out it says "OK <place>" and waits to be driven.
#
#   laptop -> autobot   "L rkbgrkbgr"  drawing marbles in load order (column 1 top->bottom, col 2, col 3)
#                       "Z rgb"        zone colors A, B, C by hand (normally from MQTT)
#                       "GO"           marbles are loaded: pre-spin the dispenser, answer READY
#                       "A <place>"    "I parked at <place>": DRAW 1..3, ZONE A..C, HOME
#                       "T OK"         the turn asked for with "T R" / "T B" is finished
#   autobot -> laptop   "READY"        pre-spin done, start driving
#                       "Q rkb|rw?"    marbles still to dispense: drawing | zones (? = color not known yet)
#                       "M r"          color of the marble at the dispenser
#                       "T R"          wrong marble: turn me REJECT_TURN_DEG to the right, then "T OK"
#                       "T B"          turn me back to the parked heading, then "T OK"
#                       "OK <place>"   right marble dispensed here: drive me to the next stop
#                       "N"            out of marbles: take me to the Loading Dock, reload, send "GO"
#                       "Z rgb"        zone colors it got from MQTT
#                       "E <text>"     note for the screen
#                       "D"            at HOME, everything done
#
# Color letters: r red, g green, b blue, k black, w white.

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio

try:
    from time import ticks_ms, ticks_diff
except ImportError:                         # laptop test
    import time as _t

    def ticks_ms():
        return int(_t.monotonic() * 1000)

    def ticks_diff(a, b):
        return a - b

CODE = {"r": "red", "g": "green", "b": "blue", "k": "black", "w": "white"}
NAME = {v: k for k, v in CODE.items()}
ZONES = ("A", "B", "C")


def parse_zone_message(text):
    """Milan's MQTT message -> {"A": "r", "B": "g", "C": "b"} or None.
    Accepts {"A": "red", "B": "white", "C": "green"} (the format in the rules),
    ["red", "green", "blue"], red,green,blue, A:red B:green C:blue, or rgb."""
    text = text.strip()
    try:
        import json
        data = json.loads(text)
        if isinstance(data, dict):
            out = {}
            for k, v in data.items():
                k = str(k).strip().upper()[-1:]
                c = _code(v)
                if k in ZONES and c:
                    out[k] = c
            return out if len(out) == 3 else None
        if isinstance(data, list):
            text = ",".join(str(x) for x in data)
    except Exception:
        pass
    words = text.replace(":", " ").replace(",", " ").replace(";", " ").split()
    pairs = {}
    order = []
    i = 0
    while i < len(words):
        w = words[i].strip("\"'[]{}")
        if w.upper() in ZONES and i + 1 < len(words):
            c = _code(words[i + 1].strip("\"'[]{}"))
            if c:
                pairs[w.upper()] = c
                i += 2
                continue
        c = _code(w)
        if c:
            order.append(c)
        i += 1
    if len(pairs) == 3:
        return pairs
    if not order and len(words) == 1 and len(words[0]) == 3:   # "rgb"
        order = [ch for ch in words[0].lower() if ch in CODE]
    if len(order) == 3:
        return dict(zip(ZONES, order))
    return None


def _code(v):
    v = str(v).strip().lower()
    if v in CODE:
        return v
    return NAME.get(v)


async def _sleep_ms(ms):
    await asyncio.sleep(ms / 1000)


class Mission:
    """Hardware is passed in, so this file has none:
      send(text)          notify the laptop
      read_color()        -> (color_name, votes) from the camera, (None, 0) = no answer
      step()              async: turn the dispenser one slot (the marble at the camera comes
                          out), returns False if the dispenser jammed
      dispense(place)     async: dispense the RIGHT marble at place (main.py turns to the
                          chute first if chutes.USE_IN_MISSION), returns False if jammed
      sound(name)         async: buzzer sound ("happy", "mad", "sad") or None
      timed_turn(dir)     async: turn without the laptop, dir "R" (right) or "B" (back)
    """

    def __init__(self, send, read_color, step, dispense, sound=None, timed_turn=None,
                 min_votes=6, settle_ms=600, no_marble_ms=10000, prespin_steps=2,
                 max_empty_steps=12, reject_turn="laptop", turn_timeout_ms=20000,
                 reject_unknown=True, between_ms=500):
        self.send = send
        self.read_color = read_color
        self.step = step
        self.dispense = dispense
        self.sound = sound
        self.timed_turn = timed_turn
        self.min_votes = min_votes
        self.settle_ms = settle_ms
        self.no_marble_ms = no_marble_ms
        self.prespin_steps = prespin_steps
        self.max_empty_steps = max_empty_steps
        self.reject_turn = reject_turn          # "laptop" (overhead cam), "timed" (wheels by time), "none"
        self.turn_timeout_ms = turn_timeout_ms
        self.reject_unknown = reject_unknown
        self.between_ms = between_ms

        self.draw = ""            # drawing colors in load order, e.g. "rkbgrkbgr"
        self.idx = 0              # next drawing marble to place
        self.zones = {}           # {"A": "r", ...}
        self.zones_done = []
        self.prespun = False
        self.loaded = False       # True after "GO" (marbles in, dispenser lined up)
        self.busy = False         # True while pre-spinning or handling a stop (motors held)
        self.turning = False      # True while the LAPTOP turns the robot (drive packets allowed)
        self._turn_ok = False
        self.rejected = 0
        self.dispensed = 0
        self.done = False
        self.state = "waiting for list"

    # ---------- the dispensing order ----------
    def queue(self):
        z = "".join(self.zones.get(k, "?") for k in ZONES if k not in self.zones_done)
        return self.draw[self.idx:] + "|" + z

    def report_queue(self):
        self.send("Q " + self.queue())

    def print_order(self):
        print("dispensing order:")
        n = 0
        for i, c in enumerate(self.draw):
            n += 1
            print("  %d. DRAW    %-6s %s" % (n, CODE.get(c, c), "done" if i < self.idx else ""))
        for z in ZONES:
            n += 1
            c = self.zones.get(z)
            print("  %d. ZONE %s  %-6s %s" % (n, z, CODE.get(c, "?") if c else "?",
                                             "done" if z in self.zones_done else ""))

    def want_for(self, place):
        """Color letter that belongs at this place, '' if nothing is needed, None if not known yet."""
        if place.startswith("DRAW"):
            return self.draw[self.idx] if self.idx < len(self.draw) else ""
        if place.startswith("ZONE"):
            z = place.split()[-1]
            if z in self.zones_done:
                return ""
            return self.zones.get(z)
        return ""

    # ---------- messages from the laptop / MQTT ----------
    def set_zones(self, zones):
        if zones and zones != self.zones:
            self.zones = zones
            self.send("Z " + "".join(zones[z] for z in ZONES))
            self.report_queue()
            self.print_order()

    async def handle(self, text):
        text = text.strip()
        if text.startswith("L "):
            draw = "".join(c for c in text[2:].strip().lower() if c in CODE)
            if draw == self.draw and (self.idx or self.loaded):     # laptop reconnected: carry on
                self.report_queue()
                if self.loaded:
                    self.send("READY")
                return
            self.draw, self.idx, self.zones_done = draw, 0, []
            self.done = False
            self.state = "waiting for GO (load the marbles)"
            self.print_order()
            self.report_queue()
        elif text.startswith("Z "):
            self.set_zones(parse_zone_message(text[2:]))
        elif text == "T OK":
            self._turn_ok = True
        elif text == "S":
            # calibration (tilt_cal.py): turn the dispenser one slot NOW, no color check
            if self.busy:
                return
            self.busy = True                 # wheels are held still while it dispenses
            try:
                ok = await self.step()
                self.send("S OK" if ok else "S JAM")
            finally:
                self.busy = False
        elif text == "GO":
            if not self.busy:
                await self.go()
        elif text.startswith("A "):
            if self.busy:
                return
            self.busy = True
            try:
                await self.at_stop(text[2:].strip())
            except Exception as e:
                print("error at stop:", e)
                self.send("E error: %s" % e)
            finally:
                self.busy = False
                self.turning = False

    # ---------- start / reload ----------
    async def go(self):
        self.busy = True
        try:
            if not self.prespun and self.prespin_steps > 0:
                self.state = "pre-spin"
                for i in range(self.prespin_steps):
                    print("pre-spin %d/%d" % (i + 1, self.prespin_steps))
                    if not await self.step():
                        self.send("E dispenser jammed during pre-spin")
                        await self._sound("sad")
                        return
                    await _sleep_ms(self.between_ms)
                self.prespun = True
            self.loaded = True
            self.state = "ready"
            self.send("READY")
        finally:
            self.busy = False

    # ---------- camera ----------
    async def read_marble(self):
        """Wait until the camera says the same thing (a color or 'empty') for settle_ms.
        Returns the color letter, 'empty', 'unknown' (camera answers but can't tell for
        no_marble_ms), or None (camera not answering)."""
        t0 = ticks_ms()
        first, since = None, ticks_ms()
        answered = False
        while ticks_diff(ticks_ms(), t0) < self.no_marble_ms:
            name, votes = self.read_color()
            if name is not None:
                answered = True
            c = None
            if name and votes >= self.min_votes:
                c = "empty" if name == "empty" else NAME.get(name)
            if c and c == first:
                if ticks_diff(ticks_ms(), since) >= self.settle_ms:
                    return c
            else:
                first, since = c, ticks_ms()
            await _sleep_ms(100)
        return "unknown" if answered else None

    # ---------- turning (to throw a wrong marble out away from the zone) ----------
    async def turn(self, direction):
        """direction 'R' = turn right (away from the zone), 'B' = back to the parked heading."""
        if self.reject_turn == "none":
            return True
        if self.reject_turn == "timed" and self.timed_turn:
            await self.timed_turn(direction)
            return True
        self._turn_ok = False
        self.turning = True                   # main.py lets the laptop's drive packets through
        self.send("T " + direction)
        t0 = ticks_ms()
        try:
            while not self._turn_ok:
                if ticks_diff(ticks_ms(), t0) > self.turn_timeout_ms:
                    self.send("E no T OK from laptop in %d s" % (self.turn_timeout_ms // 1000))
                    if self.timed_turn:
                        self.turning = False
                        await self.timed_turn(direction)
                        return True
                    return False
                await _sleep_ms(50)
            return True
        finally:
            self.turning = False

    async def reject(self, why):
        """Throw the marble at the dispenser out sideways (not into the zone or chute)."""
        print("reject:", why)
        self.state = "rejecting " + why
        await self._sound("mad")
        if not await self.turn("R"):
            self.send("E turn failed: not rejecting")
            return False
        ok = await self.step()
        self.rejected += 1
        await _sleep_ms(self.between_ms)
        if not await self.turn("B"):
            self.send("E turn back failed")
            return False
        if not ok:
            self.send("E dispenser jammed")
        return ok

    # ---------- one stop ----------
    async def at_stop(self, place):
        print("parked at", place)
        if place == "HOME":
            self.done = True
            self.state = "done"
            self.send("D")
            return
        if not (place.startswith("DRAW") or place.startswith("ZONE")):
            self.send("OK " + place)
            return

        while True:                                # zone colors may still be on their way
            want = self.want_for(place)
            if want is not None:
                break
            self.send("E waiting for zone colors")
            await _sleep_ms(2000)
        if want == "":
            self.send("E nothing needed at " + place)
            self.send("OK " + place)
            return

        empties = 0
        self.state = "checking marble for " + place
        while True:
            c = await self.read_marble()
            if c is None:
                self.send("E camera not answering")
                await _sleep_ms(1000)
                continue
            if c == "empty":
                empties += 1
                if empties > self.max_empty_steps:
                    self.loaded = False
                    self.state = "out of marbles"
                    await self._sound("sad")
                    self.send("N")                  # laptop: to LOAD, reload, "GO", back here
                    return
                print("empty slot -> step (%d)" % empties)
                if not await self.step():
                    self.send("E dispenser jammed")
                    return
                await _sleep_ms(self.between_ms)
                continue
            empties = 0
            self.send("M " + c)
            if c == want:
                self.state = "dispensing " + CODE[c]
                if not await self.dispense(place):
                    self.send("E dispenser jammed")
                    return
                await self._sound("happy")
                self.dispensed += 1
                if place.startswith("DRAW"):
                    self.idx += 1
                else:
                    self.zones_done.append(place.split()[-1])
                self.report_queue()
                self.print_order()
                self.state = "waiting for drive"
                self.send("OK " + place)
                return
            if c == "unknown" and not self.reject_unknown:
                self.send("E can't tell the color, trying again")
                continue
            if not await self.reject("%s, need %s" % (c, CODE.get(want, want))):
                return

    async def _sound(self, name):
        if self.sound and name:
            try:
                await self.sound(name)
            except Exception as e:
                print("sound:", e)
