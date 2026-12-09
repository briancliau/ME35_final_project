"""
marble_colors.py - runs on the LAPTOP (regular Python 3, not MicroPython).
Only needs Pillow to open the JPEG:  pip install pillow

Reads the goal picture (a 3x3 grid of marbles) and says the color of each
marble and how many of each color you need.

    python marble_colors.py goal.jpg

Example output:
    row 1:  red    empty  blue
    row 2:  empty  black  empty
    row 3:  green  empty  red
    needed: red 2, green 1, blue 1, black 1  (5 marbles)
    load order (by column, top to bottom):
      1. red    (col 1, row 1)
      2. green  (col 1, row 3)
      3. black  (col 2, row 2)
      4. blue   (col 3, row 1)
      5. red    (col 3, row 3)

How it works: the picture is split into 3 x 3 equal cells. In each cell it
takes the middle patch (SAMPLE_SIZE of the cell), finds the median color there
and picks the closest color in REFERENCE. Closest to white/background = empty.

If the grid doesn't fill the whole picture, set CROP to the grid's box.
"""

import sys
from PIL import Image

# ===================== SETTINGS =====================
GRID = 3
SAMPLE_SIZE = 0.3      # middle 30% of each cell is sampled (keeps grid lines out)
CROP = None            # (left, top, right, bottom) in pixels if the grid isn't the whole picture
# Reference colors (R, G, B). Adjust to match the colors used in goal.jpg.
REFERENCE = {
    "red":   (220, 30, 30),
    "green": (40, 170, 40),
    "blue":  (30, 60, 200),
    "black": (25, 25, 25),
    "empty": (255, 255, 255),
}
# ====================================================


def median(values):
    values = sorted(values)
    return values[len(values) // 2]


def cell_color(img, box):
    """Median RGB of the middle patch of a cell, and its closest reference name."""
    left, top, right, bottom = box
    w, h = right - left, bottom - top
    mx, my = int(w * (1 - SAMPLE_SIZE) / 2), int(h * (1 - SAMPLE_SIZE) / 2)
    patch = img.crop((left + mx, top + my, right - mx, bottom - my))
    px = patch.load()
    pixels = [px[x, y] for y in range(patch.height) for x in range(patch.width)]
    rgb = tuple(median([p[i] for p in pixels]) for i in range(3))
    name = min(REFERENCE, key=lambda n: sum((a - b) ** 2 for a, b in zip(rgb, REFERENCE[n])))
    return name, rgb


def read_goal(path):
    img = Image.open(path).convert("RGB")
    if CROP:
        img = img.crop(CROP)
    W, H = img.size
    grid = []
    for r in range(GRID):
        row = []
        for c in range(GRID):
            box = (c * W // GRID, r * H // GRID, (c + 1) * W // GRID, (r + 1) * H // GRID)
            row.append(cell_color(img, box))
        grid.append(row)
    return grid


def load_order(grid):
    """Marbles in load order: column 1 (top to bottom), then column 2, then column 3.
    Returns a list of (color, row, col), 1-based, skipping empty cells."""
    order = []
    for c in range(GRID):
        for r in range(GRID):
            name = grid[r][c][0]
            if name != "empty":
                order.append((name, r + 1, c + 1))
    return order


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "goal.jpg"
    grid = read_goal(path)
    counts = {}
    for i, row in enumerate(grid):
        print("row %d:  %s" % (i + 1, "  ".join("%-6s" % name for name, _ in row)))
        for name, _ in row:
            if name != "empty":
                counts[name] = counts.get(name, 0) + 1
    print("needed: %s  (%d marbles)" % (
        ", ".join("%s %d" % (k, v) for k, v in counts.items()) or "nothing",
        sum(counts.values())))
    order = load_order(grid)
    print("load order (by column, top to bottom):")
    for n, (name, r, c) in enumerate(order, 1):
        print("  %d. %-6s (col %d, row %d)" % (n, name, c, r))
    if "-v" in sys.argv:   # show the measured colors, handy for tuning REFERENCE
        for i, row in enumerate(grid):
            print("row %d RGB: %s" % (i + 1, "  ".join(str(rgb) for _, rgb in row)))
    return grid, counts


if __name__ == "__main__":
    main()
