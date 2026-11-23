#!/usr/bin/env python3
"""Generate the Nav2 static map of the Unity simulator room.

The room is built by DiffDriveRoomBuilder (robots-unity-sim) with an
inner size of 4.0 x 4.0 m and a wall thickness of 0.05 m, centred on the
origin. The robot starts at the room centre, so the map origin coincides
with the ROS odom origin at startup.

Usage:
    python3 generate_sim_map.py            # write maps/map_sim.pgm
    python3 generate_sim_map.py --verify   # check the committed map
"""

import argparse
import os
import sys

RESOLUTION = 0.05
SIZE = 100  # cells per side (5.0 m x 5.0 m)
ORIGIN_X = -2.5
ORIGIN_Y = -2.5
WALL_INNER = 2.0  # inner face of the walls
WALL_OUTER = 2.05  # outer face (inner face + wall thickness)

# Pixel values in the PGM for trinary map_server loading (negate: 0).
# map_server converts a pixel value v to an occupancy probability
# (255 - v) / 255 and compares it with the thresholds in the map yaml
# (occupied_thresh 0.65, free_thresh 0.25). UNKNOWN therefore uses a
# mid grey whose probability (about 0.5) falls between the thresholds;
# the map_saver convention of 205 would give about 0.20 and load as
# free. Verified against nav2_map_server 1.3.14.
FREE = 254
OCCUPIED = 0
UNKNOWN = 128

MAPS_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), os.pardir, "maps"
)
PGM_PATH = os.path.normpath(os.path.join(MAPS_DIR, "map_sim.pgm"))


def cell_center(col, row):
    """Map coordinates of a cell centre. Row 0 is the top row (max y)."""
    x = ORIGIN_X + (col + 0.5) * RESOLUTION
    y = ORIGIN_Y + (SIZE - row - 0.5) * RESOLUTION
    return x, y


def classify(x, y):
    """Occupancy of the cell whose centre is at map coordinates (x, y)."""
    d = max(abs(x), abs(y))
    if d < WALL_INNER:
        return FREE
    if d < WALL_OUTER:
        return OCCUPIED
    return UNKNOWN


def render_pixels():
    """Return the PGM pixel bytes (row-major, top row first)."""
    pixels = bytearray()
    for row in range(SIZE):
        for col in range(SIZE):
            x, y = cell_center(col, row)
            pixels.append(classify(x, y))
    return bytes(pixels)


def pgm_bytes():
    header = "P5\n{} {}\n255\n".format(SIZE, SIZE).encode("ascii")
    return header + render_pixels()


def write_map(path=PGM_PATH):
    with open(path, "wb") as f:
        f.write(pgm_bytes())


def load_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    header, _, pixels = data.partition(b"255\n")
    lines = header.split(b"\n")
    if lines[0] != b"P5":
        raise ValueError("not a P5 pgm: {}".format(path))
    width, height = (int(v) for v in lines[1].split())
    if len(pixels) != width * height:
        raise ValueError("pixel count mismatch in {}".format(path))
    return width, height, pixels


def value_at(pixels, x, y):
    """Pixel value of the cell containing map coordinates (x, y)."""
    col = int((x - ORIGIN_X) / RESOLUTION)
    row = SIZE - 1 - int((y - ORIGIN_Y) / RESOLUTION)
    if not (0 <= col < SIZE and 0 <= row < SIZE):
        raise ValueError("point outside the map: ({}, {})".format(x, y))
    return pixels[row * SIZE + col]


# Points whose occupancy is known from the room geometry. Used by
# --verify and by the unit tests.
SAMPLE_POINTS = [
    # (x, y, expected, description)
    (0.0, 0.0, FREE, "room centre (robot start pose)"),
    (1.2, 1.2, FREE, "goal candidate G1"),
    (-1.2, 1.0, FREE, "goal candidate G2"),
    (-1.0, -1.2, FREE, "goal candidate G3"),
    (2.02, 0.0, OCCUPIED, "east wall band"),
    (-2.02, 0.5, OCCUPIED, "west wall band"),
    (0.0, 2.02, OCCUPIED, "north wall band"),
    (0.5, -2.02, OCCUPIED, "south wall band"),
    (2.4, 0.0, UNKNOWN, "outside the room (east)"),
    (-2.4, -2.4, UNKNOWN, "outside the room (corner)"),
]


def verify(path=PGM_PATH):
    width, height, pixels = load_pgm(path)
    failures = []
    if (width, height) != (SIZE, SIZE):
        failures.append("size is {}x{}, expected {}x{}".format(
            width, height, SIZE, SIZE))
    with open(path, "rb") as f:
        if f.read() != pgm_bytes():
            failures.append("file content differs from a fresh render "
                            "(map is stale or generation is not "
                            "deterministic)")
    for x, y, expected, description in SAMPLE_POINTS:
        actual = value_at(pixels, x, y)
        if actual != expected:
            failures.append("{}: value {} at ({}, {}), expected {}".format(
                description, actual, x, y, expected))
    return failures


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--verify", action="store_true",
        help="check the committed map instead of writing it")
    args = parser.parse_args(argv)
    if args.verify:
        failures = verify()
        if failures:
            for failure in failures:
                print("FAIL: {}".format(failure), file=sys.stderr)
            return 1
        print("map_sim.pgm OK: {}x{} cells, resolution {} m, "
              "origin [{}, {}, 0]".format(SIZE, SIZE, RESOLUTION,
                                          ORIGIN_X, ORIGIN_Y))
        return 0
    write_map()
    print("wrote {}".format(PGM_PATH))
    return 0


if __name__ == "__main__":
    sys.exit(main())
