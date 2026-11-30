#!/usr/bin/env python3
"""Offline pre-flight check for the CBGL ROS 2 port.

This script does NOT need ROS, CGAL, FFTW3 or a C++ compiler. It reads the real
recorded data and answers the questions that would otherwise only be answered by
a failing run of the ported algorithm:

  1. How does the PGM map classify under map_server's trinary rule with the
     thresholds in the YAML? (205/"unknown" pixels are FREE at free_thresh=0.25,
     which inflates CBGL's hypothesis count.)
  2. Is the ground-truth pose of patrol point 3 inside the map's free space?
  3. Does a ray cast from that ground-truth pose against the map reproduce the
     recorded scan? This validates, all at once: the map origin, the y flip
     between image rows and occupancy-grid rows, the beam angle convention
     (angle_min + i*angle_increment, counter-clockwise), and the sign implied by
     CBGL's `laser_z_orientation`.

Usage:
  python3 tools/verify_data_conventions.py \
      --map real_data/my_map_20260922.pgm \
      --yaml real_data/my_map_20260922.yaml \
      --scan real_data/realscan.json \
      --frame 0 --truth 11.574 7.048 -29.0
"""

import argparse
import collections
import json
import math
import os
import sys

DEFAULT_MAP = os.path.join("real_data", "my_map_20260922.pgm")
DEFAULT_YAML = os.path.join("real_data", "my_map_20260922.yaml")
DEFAULT_SCAN = os.path.join("real_data", "realscan.json")


def read_pgm(path):
    """Minimal binary (P5) PGM reader: returns (width, height, maxval, bytes)."""
    with open(path, "rb") as fh:
        data = fh.read()
    i = 0
    tokens = []
    while len(tokens) < 4:
        while i < len(data) and data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while i < len(data) and data[i:i + 1] != b"\n":
                i += 1
            continue
        j = i
        while j < len(data) and not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    i += 1  # single whitespace byte after maxval
    magic, width, height, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic != b"P5":
        raise ValueError("only binary P5 PGM is supported, got %r" % magic)
    pixels = data[i:i + width * height]
    if len(pixels) != width * height:
        raise ValueError("truncated PGM: %d pixels for %dx%d" % (len(pixels), width, height))
    return width, height, maxval, pixels


def read_yaml_like(path):
    """Tiny reader for the flat map YAML written by map_server / nav2."""
    out = {}
    with open(path, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.split("#", 1)[0].strip()
            if not line or ":" not in line:
                continue
            key, value = line.split(":", 1)
            out[key.strip()] = value.strip()
    return out


def parse_scalar(text):
    text = text.strip()
    if text.startswith("[") and text.endswith("]"):
        return [float(v) for v in text[1:-1].split(",")]
    try:
        return float(text)
    except ValueError:
        return text.strip('"\'')


def classify(pixels, occupied_thresh, free_thresh, negate):
    """map_server TRINARY: occ = (255 - v)/255; occ > occupied -> 100,
    occ < free -> 0, else -1."""
    out = bytearray(len(pixels))
    counts = collections.Counter()
    for idx, value in enumerate(pixels):
        occ = (255.0 - value) / 255.0
        if negate:
            occ = 1.0 - occ
        if occ > occupied_thresh:
            state = 100
        elif occ < free_thresh:
            state = 0
        else:
            state = -1
        out[idx] = state & 0xFF
        counts[state] += 1
    return out, counts


class Grid:
    """Occupancy grid in ROS OccupancyGrid convention.

    data is row-major, row 0 is the LOWEST y (map_server flips the image), so the
    image row for grid row j is (height - 1 - j).
    """

    def __init__(self, width, height, resolution, origin_x, origin_y, data):
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = data

    def at_image(self, col, row):
        if col < 0 or col >= self.width or row < 0 or row >= self.height:
            return None
        grid_row = self.height - 1 - row
        return self.data[grid_row * self.width + col]

    def occupied_image(self, col, row):
        return self.at_image(col, row) == 100

    def world_to_image(self, x, y):
        return ((x - self.origin_x) / self.resolution,
                self.height - 1 - (y - self.origin_y) / self.resolution)

    def is_free_world(self, x, y):
        col, row = self.world_to_image(x, y)
        return self.at_image(int(math.floor(col)), int(math.floor(row))) == 0


def cast(grid, x, y, angle, max_range, step):
    """Ray march in world coordinates until an occupied cell is met."""
    ca, sa = math.cos(angle), math.sin(angle)
    t = 0.0
    while t < max_range:
        col, row = grid.world_to_image(x + ca * t, y + sa * t)
        c, r = int(math.floor(col)), int(math.floor(row))
        if c < 0 or c >= grid.width or r < 0 or r >= grid.height:
            return max_range
        if grid.occupied_image(c, r):
            return t
        t += step
    return max_range


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", default=DEFAULT_MAP)
    ap.add_argument("--yaml", dest="yaml_path", default=DEFAULT_YAML)
    ap.add_argument("--scan", default=DEFAULT_SCAN)
    ap.add_argument("--frame", type=int, default=0)
    ap.add_argument("--truth", type=float, nargs=3, default=[11.574, 7.048, -29.0],
                    metavar=("X", "Y", "YAW_DEG"),
                    help="ground-truth pose (patrol point 3 by default)")
    ap.add_argument("--step", type=float, default=0.01, help="ray march step [m]")
    args = ap.parse_args(argv)

    width, height, maxval, pixels = read_pgm(args.map)
    meta = read_yaml_like(args.yaml_path)
    resolution = float(meta.get("resolution", 0.05))
    origin = parse_scalar(meta.get("origin", "[0, 0, 0]"))
    occupied_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.25))
    negate = int(float(meta.get("negate", 0)))
    mode = meta.get("mode", "trinary")

    print("map          : %s (%dx%d, maxval %d)" % (args.map, width, height, maxval))
    print("yaml         : resolution=%r origin=%r mode=%s negate=%d" % (resolution, origin, mode, negate))
    print("thresholds   : occupied_thresh=%r free_thresh=%r" % (occupied_thresh, free_thresh))
    if mode != "trinary":
        print("WARNING: only trinary is modelled; mode=%s" % mode)

    data, counts = classify(pixels, occupied_thresh, free_thresh, negate)
    total = float(width * height)
    cell_area = resolution * resolution
    print("classes      : free(0)=%d  unknown(-1)=%d  occupied(100)=%d"
          % (counts[0], counts[-1], counts[100]))
    print("free area    : %.2f m^2  (CBGL disperses dl*area = 15 * %.2f = %.0f positions)"
          % (counts[0] * cell_area, counts[0] * cell_area, 15.0 * counts[0] * cell_area))
    print("              -> at free_thresh=0.196 the 205-valued pixels would be unknown:")
    _, counts_alt = classify(pixels, occupied_thresh, 0.196, negate)
    print("                 free(0)=%d -> %.2f m^2, i.e. %.1fx fewer hypotheses"
          % (counts_alt[0], counts_alt[0] * cell_area,
             (counts[0] / counts_alt[0]) if counts_alt[0] else float("nan")))

    grid = Grid(width, height, resolution, origin[0], origin[1], data)

    tx, ty, tyaw_deg = args.truth
    tyaw = math.radians(tyaw_deg)
    print("")
    print("ground truth : (%.3f, %.3f, %.2f deg)" % (tx, ty, tyaw_deg))
    col, row = grid.world_to_image(tx, ty)
    print("               image col/row = (%.2f, %.2f), cell state = %s"
          % (col, row, grid.at_image(int(col), int(row))))
    print("               in map bounds = %s" % (0 <= col < width and 0 <= row < height))
    print("               free          = %s" % grid.is_free_world(tx, ty))

    with open(args.scan, "r", encoding="utf-8") as fh:
        scan = json.load(fh)["/scan"]
    frames = scan["frames"]
    angle_min = scan["angle_min"]
    angle_inc = scan["angle_increment"]
    range_min = scan["range_min"]
    range_max = scan["range_max"]
    frame = frames[args.frame]
    nrays = len(frame)
    print("")
    print("scan         : %d frames x %d beams, angle_min=%.6f rad, inc=%.9f rad"
          % (len(frames), nrays, angle_min, angle_inc))
    print("               angle_max(last beam)=%.6f rad, range=[%.3f, %.3f]"
          % (angle_min + (nrays - 1) * angle_inc, range_min, range_max))
    print("               frame %d: %d finite beams" % (args.frame, sum(1 for r in frame if math.isfinite(r))))

    for label, sign in (("CCW (+1, laser_z_orientation: upwards)", +1.0),
                        ("CW  (-1, mirrored)", -1.0)):
        errs = []
        for i, measured in enumerate(frame):
            if not math.isfinite(measured):
                continue
            world_angle = tyaw + sign * (angle_min + i * angle_inc)
            expected = cast(grid, tx, ty, world_angle, range_max, args.step)
            if expected >= range_max or measured >= range_max:
                continue
            errs.append(abs(expected - measured))
        if errs:
            errs.sort()
            print("  %-38s n=%4d  mean|err|=%.3f m  median=%.3f m  p90=%.3f m"
                  % (label, len(errs), sum(errs) / len(errs), errs[len(errs) // 2],
                     errs[int(0.9 * (len(errs) - 1))]))
        else:
            print("  %-38s no comparable rays" % label)
    print("")
    print("The lower of the two mean errors identifies the beam-angle sign to use.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
