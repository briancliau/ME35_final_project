# mission.py - runs on the AUTOBOT ESP32 (MicroPython). No hardware code in here,
# so the same file can be tested on a laptop.
#
# The autobot decides WHAT to do; the laptop only drives it WHERE it is told.
#
#   laptop -> autobot   "L rg.kb.g.r"  the drawing, 9 cells in drop order (. = empty cell)
#                       "Z rgb"        zone colors A, B, C (only if MQTT can't be used)
#                       "A <place>"    "I have parked at <place>"
#   autobot -> laptop   "G <place>"    go to <place>: LOAD, DRAW 1..3, ZONE A..C, REJECT, HOME
#                       "Q rgkb??"     marbles still needed, in order (? = zone color not known yet)
#                       "M r"          color of the marble it is carrying
#                       "Z rgb"        zone colors it got from MQTT
#                       "D"            everything done
#
# Color letters: r red, g green, b blue, k black.
#
# The drawing list is in drop order: lane 1 slots 1-3, lane 2 slots 1-3, lane 3 slots 1-3,
# so list position i goes in lane i // 3 + 1.
 
try:
    import uasyncio as asyncio
except ImportError:
    import asyncio
 
CODE = {"r": "red", "g": "green", "b": "blue", "k": "black"}
NAME = {v: k for k, v in CODE.items()}
ZONES = ("A", "B", "C")
 
 
def parse_zone_message(text):
    """Milan's MQTT message -> {"A": "r", "B": "g", "C": "b"} or None.
    The exact format is not known yet, so this accepts:
      {"A": "red", "B": "green", "C": "blue"}   (any case)
      ["red", "green", "blue"]                   (A, B, C in order)
      red,green,blue   /   A:red B:green C:blue   /   rgb
    """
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
 
 
class Mission:
    """send(text) notifies the laptop. read_color() returns (color_name, votes)
    from the camera. drop() is an async function that releases the marble."""
 
    def __init__(self, send, read_color, drop, min_votes=6, settle_ms=500):
        self.send = send
        self.read_color = read_color
        self.drop = drop
        self.min_votes = min_votes
        self.settle_ms = settle_ms
        self.slots = ""          # 9 chars, drop order, '.' = empty cell
        self.idx = 0             # next slot to fill
        self.zones = {}          # {"A": "r", ...}
        self.zones_done = []
        self.carrying = None
        self.last_goto = None
        self.done = False
        self.busy = False        # True while handling an "A ..." message
 
    # ---------- what is still needed ----------
    def next_slot(self):
        i = self.idx
        while i < len(self.slots) and self.slots[i] not in CODE:
            i += 1
        return i if i < len(self.slots) else None
 
    def queue(self):
        q = "".join(c for c in self.slots[self.idx:] if c in CODE)
        for z in ZONES:
            if z not in self.zones_done:
                q += self.zones.get(z, "?")
        return q
 
    def all_done(self):
        return self.slots and self.next_slot() is None and len(self.zones_done) == 3
 
    # ---------- messages to the laptop ----------
    def goto(self, place):
        self.last_goto = place
        self.send("G " + place)
 
    def report_queue(self):
        self.send("Q " + self.queue()[:16])
 
    # ---------- messages from the laptop / MQTT ----------
    def set_zones(self, zones):
        if zones and zones != self.zones:
            self.zones = zones
            self.send("Z " + "".join(zones[z] for z in ZONES))
            self.report_queue()
            print("zones:", zones)
 
    async def handle(self, text):
        text = text.strip()
        if text.startswith("L "):
            slots = text[2:].strip()[:9]
            if slots == self.slots and self.last_goto:     # laptop reconnected: carry on
                self.report_queue()
                self.goto(self.last_goto)
                return
            self.slots, self.idx, self.zones_done = slots, 0, []
            self.done = False
            print("drawing list:", slots)
            self.report_queue()
            self.goto("LOAD")
        elif text.startswith("Z "):
            self.set_zones(parse_zone_message(text[2:]))
        elif text.startswith("A "):
            if self.busy:
                return
            self.busy = True
            try:
                await self.arrived(text[2:].strip())
            finally:
                self.busy = False
 
    # ---------- the job ----------
    async def wait_marble(self):
        """Wait until the camera sees the same real color for settle_ms."""
        first, since = None, 0
        while True:
            name, votes = self.read_color()
            c = NAME.get(name) if votes >= self.min_votes else None
            if c and c == first:
                since += 100
                if since >= self.settle_ms:
                    return c
            else:
                first, since = c, 0
            await asyncio.sleep(0.1)
 
    def current_color(self):
        name, votes = self.read_color()
        return NAME.get(name) if votes >= self.min_votes else None
 
    async def decide(self, c):
        """Where should the marble of color c go?"""
        i = self.next_slot()
        if i is not None:
            self.goto("DRAW %d" % (i // 3 + 1) if c == self.slots[i] else "REJECT")
            return
        while len(self.zones) < 3:                   # drawing done, zone colors not here yet
            self.send("E waiting for zones")
            for _ in range(20):
                await asyncio.sleep(0.1)
        for z in ZONES:
            if z not in self.zones_done and self.zones[z] == c:
                self.goto("ZONE " + z)
                return
        self.goto("REJECT")
 
    async def arrived(self, place):
        print("arrived at", place)
        if place in ("LOAD",):
            self.send("E waiting for marble")
            c = await self.wait_marble()
            self.carrying = c
            self.send("M " + c)
            await self.decide(c)
            return
        if place == "HOME":
            self.send("D")
            return
 
        # Drop places: check the marble again right before dropping.
        c = self.current_color()
        if c is None:                                  # lost it on the way
            self.carrying = None
            self.goto("LOAD")
            return
        if place.startswith("DRAW"):
            i = self.next_slot()
            lane = int(place.split()[1])
            if i is None or c != self.slots[i] or lane != i // 3 + 1:
                await self.decide(c)                  # wrong marble or wrong lane
                return
            await self.drop()
            self.idx = i + 1
        elif place.startswith("ZONE"):
            z = place.split()[1]
            if z in self.zones_done or self.zones.get(z) != c:
                await self.decide(c)
                return
            await self.drop()
            self.zones_done.append(z)
        elif place == "REJECT":
            await self.drop()
        self.carrying = None
        self.report_queue()
        if self.all_done():
            self.done = True
            self.goto("HOME")
        else:
            self.goto("LOAD")
 