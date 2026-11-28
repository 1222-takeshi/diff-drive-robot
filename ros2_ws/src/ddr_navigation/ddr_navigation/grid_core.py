"""ROS-independent core for the synthetic occupancy grid (Sim Cam).

The grid is composed from three layers, following the design in
docs/sensor-configuration-comparison.md:

- cloud layer: RTAB-Map's assembled point cloud (map frame), cut to
  a height band above the floor and projected to 2D. Visual features
  only appear where the scene has texture, so this layer alone
  cannot reproduce plain walls.
- sonar layer: range hits from the ultrasonic models, placed with
  the corrected (map-frame) robot pose. This is the main source for
  wall reproduction on plain walls.
- free layer: cells the robot has physically passed through (its
  trajectory) and the sonar beams' traversed segments are known to
  be free and are carved out.

Sonar hits and free carves vote per cell: a cell ends up occupied
only when its occupied votes beat its free votes, so a spurious
sonar endpoint (for example the beam cone grazing the floor) can be
overruled when the robot later drives through that cell. Cloud cells
are exempt from voting: RTAB-Map's optimized cloud is treated as
authoritative and is never erased by carving.

Occupied votes can be weighted (hit_weight, default 1.0 = plain
majority). A beam endpoint is a positive detection of a surface,
while a traversed cell only says this one beam saw no earlier echo,
so a hit is the stronger observation -- the same asymmetry as
log-odds occupancy mapping, where the hit update outweighs the miss
update (OctoMap). Weighting hits lets a wall cell that a few beams
ended on survive the free votes of other beams that merely crossed
it (their endpoints placed past the wall by pose error), while the
trajectory carve still overrules a spurious hit: it accumulates at
timer rate for as long as the robot sits on or crosses the cell.

A hit endpoint can also vote for the cell just beyond its own
cell's far edge along the beam (boundary-aware voting, tolerance
boundary_tolerance, default 0 = off). Cell coordinates line up
with the room geometry, so a wall face sits exactly on a cell
boundary: an endpoint that physically lies on the face is
quantized to one side or the other by sub-centimetre placement
differences, and for the south and west walls the face cell is
systematically the one the endpoint does not fall into (Issue
#157). Which side of a boundary an endpoint belongs to is not
decidable within the endpoint placement uncertainty (a few
centimetres), so an endpoint within the tolerance of the far edge
votes for both cells. This is not an unconditional one-cell
dilation: only endpoints already within the tolerance of the edge
extend, and the extension is a vote like any other hit, so free
votes and the trajectory carve still apply to the neighbour cell.
The side effect is that occupancy at any reflecting surface can
grow by up to one cell in the beam direction.
"""

import math
import os

# OccupancyGrid cell values.
FREE = 0
OCCUPIED = 100
UNKNOWN = -1

# PGM pixel values for trinary map_server loading (negate: 0).
# Same convention as ddr_navigation's generate_sim_map.py: the
# map_saver convention of 205 for unknown would give about 0.20 and
# load as free with the free_thresh used in the map YAML, so 128 is
# used instead.
PGM_OCCUPIED = 0
PGM_UNKNOWN = 128
PGM_FREE = 254

_VALUE_TO_PGM = {OCCUPIED: PGM_OCCUPIED, UNKNOWN: PGM_UNKNOWN, FREE: PGM_FREE}
_PGM_TO_VALUE = {PGM_OCCUPIED: OCCUPIED, PGM_UNKNOWN: UNKNOWN, PGM_FREE: FREE}


class GridSpec:
    """Geometry of the synthetic grid.

    Defaults match the existing simulator map (maps/map_sim.yaml):
    resolution 0.05 m, origin (-2.5, -2.5), 100x100 cells, so cell
    coordinates line up with the known room geometry (inner wall
    faces at |x| = |y| = 2.0 m) for later wall-reproduction
    measurements.
    """

    def __init__(self, resolution=0.05, width=100, height=100,
                 origin_x=-2.5, origin_y=-2.5):
        if resolution <= 0:
            raise ValueError("resolution must be positive")
        if width <= 0 or height <= 0:
            raise ValueError("width and height must be positive")
        self.resolution = float(resolution)
        self.width = int(width)
        self.height = int(height)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)

    def world_to_cell(self, x, y):
        """Cell (col, row) containing a map-frame point, or None.

        Row 0 is the lowest y (the origin side), matching the
        nav_msgs/OccupancyGrid data layout.
        """
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        if 0 <= col < self.width and 0 <= row < self.height:
            return (col, row)
        return None

    def cell_center(self, col, row):
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)


def line_cells(a, b):
    """Cells on the segment between cells a and b (Bresenham)."""
    (x0, y0), (x1, y1) = a, b
    cells = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            return cells
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy


class SyntheticGrid:
    """Layered composition of the synthetic occupancy grid."""

    def __init__(self, spec=None, hit_weight=1.0, boundary_tolerance=0.0):
        if hit_weight <= 0:
            raise ValueError("hit_weight must be positive")
        if boundary_tolerance < 0:
            raise ValueError("boundary_tolerance must not be negative")
        self.spec = spec if spec is not None else GridSpec()
        self.hit_weight = float(hit_weight)
        self.boundary_tolerance = float(boundary_tolerance)
        self._cloud_cells = set()
        self._sonar_votes = {}
        self._free_votes = {}

    # -- occupied sources ------------------------------------------------

    def set_cloud_points(self, points, z_min, z_max):
        """Replace the cloud layer from map-frame (x, y, z) points.

        Only points inside the height band [z_min, z_max] are
        projected; the band keeps floor points (z near 0) out while
        retaining wall and furniture points. Returns the number of
        occupied cells in the new layer.
        """
        cells = set()
        for x, y, z in points:
            if z_min <= z <= z_max:
                cell = self.spec.world_to_cell(x, y)
                if cell is not None:
                    cells.add(cell)
        self._cloud_cells = cells
        return len(cells)

    def add_sonar_reading(self, origin_x, origin_y, yaw, range_m,
                          max_range_m):
        """Add one range reading taken at a map-frame sensor pose.

        A finite reading shorter than max_range_m places an occupied
        vote at the beam endpoint and free votes along the traversed
        segment (excluding the endpoint cell). A reading at or beyond
        max range (including +inf) is a no-return: it only carves
        the segment out to max_range_m as free. Returns True when the
        reading produced an endpoint.
        """
        if range_m is not None and math.isfinite(range_m) \
                and range_m < max_range_m:
            reach = range_m
            hit = True
        else:
            reach = max_range_m
            hit = False
        end_x = origin_x + reach * math.cos(yaw)
        end_y = origin_y + reach * math.sin(yaw)
        start = self.spec.world_to_cell(origin_x, origin_y)
        end = self.spec.world_to_cell(end_x, end_y)
        if start is None:
            return False
        if end is None:
            # The beam leaves the grid; carve up to the border cell
            # nearest to the endpoint along the segment.
            end = self._border_cell(origin_x, origin_y, yaw)
            hit = False
        cells = line_cells(start, end)
        traversed = cells[:-1] if hit else cells
        for cell in traversed:
            self._free_votes[cell] = self._free_votes.get(cell, 0) + 1
        if hit:
            self._sonar_votes[end] = self._sonar_votes.get(end, 0) + 1
            neighbour = self._boundary_neighbour(end, end_x, end_y, yaw)
            if neighbour is not None:
                self._sonar_votes[neighbour] = \
                    self._sonar_votes.get(neighbour, 0) + 1
        return hit

    def _boundary_neighbour(self, end_cell, end_x, end_y, yaw):
        """Cell beyond the endpoint cell's far edge along the beam.

        Returns the neighbour cell when the endpoint lies within
        boundary_tolerance of the edge where the beam exits its
        cell, else None. The exit edge is the cell boundary the ray
        crosses first; at an exact corner both axes step, giving
        the diagonal cell. With boundary_tolerance 0 (the default)
        this always returns None and composition is unchanged.
        """
        tolerance = self.boundary_tolerance
        if tolerance <= 0:
            return None
        spec = self.spec
        col, row = end_cell
        dx, dy = math.cos(yaw), math.sin(yaw)
        t_x = t_y = float("inf")
        if dx > 0:
            t_x = (spec.origin_x + (col + 1) * spec.resolution
                   - end_x) / dx
        elif dx < 0:
            t_x = (end_x - (spec.origin_x + col * spec.resolution)) / -dx
        if dy > 0:
            t_y = (spec.origin_y + (row + 1) * spec.resolution
                   - end_y) / dy
        elif dy < 0:
            t_y = (end_y - (spec.origin_y + row * spec.resolution)) / -dy
        t_exit = min(t_x, t_y)
        if t_exit > tolerance:
            return None
        ncol, nrow = col, row
        # Both axes step when their exit distances agree to within
        # floating-point noise (the ray leaves through the corner).
        if t_x - t_exit <= 1e-9:
            ncol += 1 if dx > 0 else -1
        if t_y - t_exit <= 1e-9:
            nrow += 1 if dy > 0 else -1
        if (ncol, nrow) == end_cell:
            return None
        if 0 <= ncol < spec.width and 0 <= nrow < spec.height:
            return (ncol, nrow)
        return None

    def _border_cell(self, origin_x, origin_y, yaw):
        """Last in-grid cell along a ray from a map-frame pose."""
        spec = self.spec
        x_max = spec.origin_x + spec.width * spec.resolution
        y_max = spec.origin_y + spec.height * spec.resolution
        t = float("inf")
        dx, dy = math.cos(yaw), math.sin(yaw)
        if dx > 0:
            t = min(t, (x_max - 1e-9 - origin_x) / dx)
        elif dx < 0:
            t = min(t, (spec.origin_x + 1e-9 - origin_x) / dx)
        if dy > 0:
            t = min(t, (y_max - 1e-9 - origin_y) / dy)
        elif dy < 0:
            t = min(t, (spec.origin_y + 1e-9 - origin_y) / dy)
        cell = spec.world_to_cell(origin_x + t * dx, origin_y + t * dy)
        if cell is None:  # numerical fallback: clamp into the grid
            col = min(max(int((origin_x + t * dx - spec.origin_x)
                              / spec.resolution), 0), spec.width - 1)
            row = min(max(int((origin_y + t * dy - spec.origin_y)
                              / spec.resolution), 0), spec.height - 1)
            cell = (col, row)
        return cell

    # -- free source ------------------------------------------------------

    def carve_trajectory(self, x, y, radius):
        """Vote the disk around a map-frame robot position as free."""
        if radius < 0:
            raise ValueError("radius must not be negative")
        spec = self.spec
        col0 = int(math.floor((x - radius - spec.origin_x)
                              / spec.resolution))
        col1 = int(math.floor((x + radius - spec.origin_x)
                              / spec.resolution))
        row0 = int(math.floor((y - radius - spec.origin_y)
                              / spec.resolution))
        row1 = int(math.floor((y + radius - spec.origin_y)
                              / spec.resolution))
        for row in range(max(row0, 0), min(row1, spec.height - 1) + 1):
            for col in range(max(col0, 0), min(col1, spec.width - 1) + 1):
                cx, cy = spec.cell_center(col, row)
                if (cx - x) ** 2 + (cy - y) ** 2 <= radius ** 2:
                    cell = (col, row)
                    self._free_votes[cell] = \
                        self._free_votes.get(cell, 0) + 1

    # -- results ----------------------------------------------------------

    def value_at(self, col, row):
        cell = (col, row)
        if cell in self._cloud_cells:
            return OCCUPIED
        occupied_votes = self._sonar_votes.get(cell, 0) * self.hit_weight
        free_votes = self._free_votes.get(cell, 0)
        if occupied_votes > free_votes:
            return OCCUPIED
        if free_votes > occupied_votes:
            return FREE
        return UNKNOWN

    def occupancy_data(self):
        """Cell values in nav_msgs/OccupancyGrid order.

        Row-major, row 0 first; row 0 is the lowest y (origin side).
        """
        data = []
        for row in range(self.spec.height):
            for col in range(self.spec.width):
                data.append(self.value_at(col, row))
        return data

    def counts(self):
        """(occupied, free, unknown) cell counts of the composed grid."""
        occupied = free = unknown = 0
        for value in self.occupancy_data():
            if value == OCCUPIED:
                occupied += 1
            elif value == FREE:
                free += 1
            else:
                unknown += 1
        return (occupied, free, unknown)

    # -- map files (map_server format) -------------------------------------

    def pgm_bytes(self):
        """PGM (P5) bytes; the top row is the highest y."""
        spec = self.spec
        header = "P5\n{} {}\n255\n".format(spec.width, spec.height)
        body = bytearray()
        for row in range(spec.height - 1, -1, -1):
            for col in range(spec.width):
                body.append(_VALUE_TO_PGM[self.value_at(col, row)])
        return header.encode("ascii") + bytes(body)

    def map_yaml(self, image_name):
        spec = self.spec
        return (
            "image: {}\n".format(image_name)
            + "mode: trinary\n"
            + "resolution: {:g}\n".format(spec.resolution)
            + "origin: [{:g}, {:g}, 0.0]\n".format(spec.origin_x,
                                                   spec.origin_y)
            + "negate: 0\n"
            + "occupied_thresh: 0.65\n"
            + "free_thresh: 0.25\n"
        )

    def write_map_files(self, directory, name):
        """Write <name>.pgm and <name>.yaml; returns the PGM path."""
        os.makedirs(directory, exist_ok=True)
        pgm_path = os.path.join(directory, name + ".pgm")
        with open(pgm_path, "wb") as f:
            f.write(self.pgm_bytes())
        with open(os.path.join(directory, name + ".yaml"), "w",
                  encoding="utf-8") as f:
            f.write(self.map_yaml(name + ".pgm"))
        return pgm_path


def load_pgm(path):
    """Load a P5 PGM file; returns (width, height, pixel bytes)."""
    with open(path, "rb") as f:
        data = f.read()
    parts = data.split(b"\n", 3)
    if len(parts) < 4 or parts[0].strip() != b"P5":
        raise ValueError("not a P5 pgm: {}".format(path))
    width, height = (int(v) for v in parts[1].split())
    pixels = parts[3]
    if len(pixels) < width * height:
        raise ValueError("truncated pgm: {}".format(path))
    return width, height, pixels[:width * height]


def values_from_pgm(width, height, pixels):
    """Occupancy values in OccupancyGrid order from PGM pixels."""
    values = []
    for row in range(height):
        pgm_row = height - 1 - row
        for col in range(width):
            values.append(_PGM_TO_VALUE[pixels[pgm_row * width + col]])
    return values
