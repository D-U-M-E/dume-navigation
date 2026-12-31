#!/usr/bin/env python3
"""Fuse SLAM Toolbox's map, Nav2's obstacle-only costmap, and recent scans.

v3 display modes for a planar scanner:
  /corrected_map: SLAM geometry, confirmed clearing, stable edges and corroborated foreground.
  /fusion_live: unsmoothed corrected SLAM with live lethal Nav2 cells.
  /costmap: original, unmodified Nav2 data. Always use independent safety logic.
Use --ros-args -p foreground:=false to hide all added live obstacles.
Use --ros-args -p wall_hold:=false to disable SLAM edge hysteresis.
Restart the process when starting a different map, even if frame names match.

Run alongside your existing SLAM/RF2O/Nav2 nodes. Never publishes to /map.
The output /corrected_map is an experimental visualization, NOT a safety map.
Confirmed ghost cells are remembered in RAM for the mapping session.
Run with --self-test to check the NumPy geometry without ROS installed.
"""
from collections import deque
from typing import Optional
from dataclasses import dataclass
import math
import sys
import time
import numpy as np


@dataclass(frozen=True)
class Pose2D:
    """A planar transform: points in a child frame -> parent frame."""
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def forward(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c*x - s*y + self.x, s*x + c*y + self.y

    def inverse(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = x - self.x, y - self.y
        return c*x + s*y, -s*x + c*y


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


@dataclass
class Grid:
    data: np.ndarray  # data[row, column] = -1 unknown, 0 free, 100 occupied
    resolution: float
    origin: Pose2D  # grid coordinates -> header.frame_id

    @classmethod
    def from_msg(cls, msg):
        info = msg.info
        if not math.isfinite(info.resolution) or info.resolution <= 0 or info.width <= 0 or info.height <= 0:
            raise ValueError('Invalid grid dimensions or resolution')
        p = info.origin.position
        if not msg.header.frame_id or not all(map(math.isfinite, (p.x, p.y, yaw(info.origin.orientation)))):
            raise ValueError("Missing frame or invalid grid origin")
        return cls(np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width),
                   info.resolution, Pose2D(p.x, p.y, yaw(info.origin.orientation)))

    def centers(self, rows, cols):
        return self.origin.forward((cols + 0.5)*self.resolution,
                                   (rows + 0.5)*self.resolution)

    def indices(self, x, y):
        x, y = self.origin.inverse(x, y)
        cols = np.floor(x/self.resolution).astype(np.int64)
        rows = np.floor(y/self.resolution).astype(np.int64)
        h, w = self.data.shape
        valid = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        return rows, cols, valid

    def sample(self, x, y):
        rows, cols, valid = self.indices(x, y)
        values = np.full(rows.shape, -1, dtype=np.int8)
        values[valid] = self.data[rows[valid], cols[valid]]
        return values


@dataclass
class Scan:
    received: float  # acquisition stamp, never callback arrival time
    pose: Pose2D  # laser -> odom, at actual scan timestamp
    ranges: np.ndarray
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float

    # received is acquisition time in ROS seconds. end_pose is optional
    # for stationary synthetic tests or sensors without a beam time interval.
    end_pose: Optional[Pose2D] = None

    def evidence(self, ox, oy, resolution, margin, max_range, extended=None):
        """Trace all valid rays in odom. Interpolate motion across the sweep.

        A vote requires a beam within half a cell of its center. A nearby
        endpoint on ANY beam vetoes clearing, even at a depth discontinuity.
        Chunked computation bounds temporary array size on larger maps.
        """
        free = np.zeros(ox.shape, bool)
        hit = np.zeros_like(free)
        n = len(self.ranges)
        if not n or not ox.size or not self.angle_increment:
            return free, hit
        valid = (np.isfinite(self.ranges) & (self.ranges >= self.range_min)
                 & (self.ranges <= self.range_max) & (self.ranges > 0))
        i = np.flatnonzero(valid)
        if not i.size:
            return free, hit
        p, q = self.pose, self.end_pose or self.pose
        fraction = i / max(n - 1, 1)
        delta = math.remainder(q.yaw - p.yaw, 2*math.pi)
        theta = self.angle_min + i*self.angle_increment + p.yaw + fraction*delta
        x = p.x + fraction*(q.x-p.x)
        y = p.y + fraction*(q.y-p.y)
        ux, uy = np.cos(theta), np.sin(theta)
        r = self.ranges[i]
        guard = max(0.8*resolution, min(margin, 0.055))
        near = np.flatnonzero(np.hypot(ox-p.x, oy-p.y) <=
                              max_range + margin + math.hypot(q.x-p.x, q.y-p.y))
        # Large pose changes make linear interpolation less trustworthy.
        stable = abs(delta) <= 0.30 and math.hypot(q.x-p.x, q.y-p.y) <= 0.25
        block = max(1, 131072 // len(i))
        for start in range(0, len(near), block):
            k = near[start:start+block]
            dx, dy = ox[k, None]-x, oy[k, None]-y
            along = dx*ux + dy*uy
            side = np.abs(dx*uy - dy*ux)
            gap = r - along
            # Dense structure gets extra clearance margin. A small systematic
            # range error should not turn a whole wall into free space.
            limit = margin if extended is None else np.where(
                extended[k, None], max(margin, 0.25), margin)
            hit[k] = np.any((side <= guard) & (np.abs(gap) <= limit), axis=1)
            if stable:
                free[k] = np.any((side <= resolution/2) & (along >= self.range_min)
                                 & (along <= max_range) & (gap > limit), axis=1)
        return free & ~hit, hit


class GhostMemory:
    """Session-local cell memory; never modifies SLAM's original map.

    Only repeated positive free-ray evidence can create a correction.
    A fresh hit, lethal costmap cell, or incompatible map alignment revokes it.
    """
    def __init__(self):
        self.grid = None
        self.frame = None
        self.alignment = None
        self.slip = (0.0, 0.0)  # how far the memory sits from the grid, in cells
        self.last_scan = -float('inf')

    def reset_arrays(self, shape):
        self.cleared = np.zeros(shape, dtype=bool)
        self.first_free = np.full(shape, -np.inf)
        self.last_free = np.full(shape, -np.inf)
        self.votes = np.zeros(shape, dtype=np.int32)

    def align(self, slam, frame, odom_from_map):
        """Keep memory when an axis-aligned SLAM grid grows or shifts by cells."""
        old = self.grid
        anchor = self.alignment
        new_meta = (slam.data.shape, slam.resolution, slam.origin)
        reset = old is None or frame != self.frame
        if anchor is not None:
            # A SLAM loop closure may move the estimated wall positions. Do not
            # blindly transfer old corrections across a material pose change.
            dx = odom_from_map.x - anchor.x
            dy = odom_from_map.y - anchor.y
            da = math.atan2(math.sin(odom_from_map.yaw-anchor.yaw),
                            math.cos(odom_from_map.yaw-anchor.yaw))
            if math.hypot(dx, dy) > 0.15 or abs(da) > math.radians(2):
                reset = True

        if reset:
            self.reset_arrays(slam.data.shape)
            self.alignment = odom_from_map
            self.slip = (0.0, 0.0)
        elif old != new_meta:
            old_shape, old_res, old_origin = old
            x, y = slam.origin.inverse(old_origin.x, old_origin.y)
            # SLAM Toolbox moves its origin by a fraction of a millimetre up to a
            # few millimetres every update. Use the nearest cell and remember the
            # rest, so many small moves still add up to the right cell.
            fx, fy = x/slam.resolution + self.slip[0], y/slam.resolution + self.slip[1]
            dc, dr = round(fx), round(fy)
            same_grid = (math.isclose(old_res, slam.resolution, rel_tol=1e-6)
                         and abs(math.remainder(old_origin.yaw-slam.origin.yaw, 2*math.pi)) < 1e-6)
            self.slip = (fx-dc, fy-dr) if same_grid else (0.0, 0.0)
            previous = (self.cleared, self.first_free, self.last_free, self.votes)
            self.reset_arrays(slam.data.shape)
            if same_grid:
                h, w = slam.data.shape
                oh, ow = old_shape
                r0, r1 = max(0, dr), min(h, oh+dr)
                c0, c1 = max(0, dc), min(w, ow+dc)
                if r1 > r0 and c1 > c0:
                    for new, prior in zip((self.cleared, self.first_free,
                                           self.last_free, self.votes), previous):
                        new[r0:r1, c0:c1] = prior[r0-dr:r1-dr, c0-dc:c1-dc]
            else:
                self.alignment = odom_from_map
        self.grid = new_meta
        self.frame = frame

    def forget(self, rows, cols):
        self.cleared[rows, cols] = False
        self.first_free[rows, cols] = -np.inf
        self.last_free[rows, cols] = -np.inf
        self.votes[rows, cols] = 0

    def update(self, slam, cost, map_from_cost, odom_from_map, scans,
               frame='map', clear_scans=3, confirmation_seconds=1.0,
               max_gap=0.65, margin=0.12, max_range=5.0):
        self.align(slam, frame, odom_from_map)
        # Never overwrite unknown or newly free cells. If SLAM itself removes
        # the obstacle, discard the old override; a later obstacle is new.
        nonoccupied = slam.data < 65
        self.cleared[nonoccupied] = False
        self.first_free[nonoccupied] = -np.inf
        self.last_free[nonoccupied] = -np.inf
        self.votes[nonoccupied] = 0

        rows, cols = np.nonzero(slam.data >= 65)
        mx, my = slam.centers(rows, cols)
        cx, cy = map_from_cost.inverse(mx, my)
        cost_values = cost.sample(cx, cy)
        cost_free = cost_values == 0
        # Keep hit detection for remembered cells even if Nav2 is unknown.
        local = cost_free | self.cleared[rows, cols] | (self.votes[rows, cols] > 0)
        lr, lc = rows[local], cols[local]
        ox, oy = odom_from_map.forward(mx[local], my[local])
        margin = max(margin, math.sqrt(2)*slam.resolution)

        # Estimate local structure without assuming axis-aligned walls.
        # At 5 cm resolution, require 9 or more returns in a 13x13 square.
        radius = max(2, int(round(.30/slam.resolution)))
        dense = window_count(slam.data >= 65, lr, lc, radius) >= max(5, round(1.5*radius))
        # Extend protection to the ends of long walls.
        core = np.zeros(slam.data.shape, bool)
        core[lr[dense], lc[dense]] = True
        dense |= window_count(core, lr, lc, max(1, radius//2)) > 0
        # Chronological, distinct scans only. Re-running a publish callback
        # must not advance the one-second timer or count an identical scan.
        for scan in sorted(scans, key=lambda item: item.received):
            t = scan.received
            if t <= self.last_scan:
                continue
            self.last_scan = t
            free, hit = scan.evidence(ox, oy, slam.resolution, margin, max_range, dense)
            # Occupied evidence wins immediately, including after we return.
            self.forget(lr[hit], lc[hit])
            # Require direct visibility. A long gap, occlusion or unknown
            # costmap cannot turn an unfinished vote into a correction.
            free &= cost_free[local] & ~hit
            rr, cc = lr[free], lc[free]
            expired = t - self.last_free[rr, cc] > max_gap
            nr, nc = rr[expired], cc[expired]
            self.first_free[nr, nc] = t
            self.votes[nr, nc] = 0
            self.last_free[rr, cc] = t
            self.votes[rr, cc] += 1
            confirmed = ((self.votes[rr, cc] >= clear_scans)
                         & (t-self.first_free[rr, cc] >= confirmation_seconds-1e-9))
            self.cleared[rr[confirmed], cc[confirmed]] = True

        # Lethal costmap cells veto both clearing and stored corrections.
        lethal = cost_values == 100
        self.forget(rows[lethal], cols[lethal])
        cr, cc = np.nonzero(cost.data == 100)
        cx, cy = cost.centers(cr, cc)
        mx, my = map_from_cost.forward(cx, cy)
        mr, mc, valid = slam.indices(mx, my)
        self.forget(mr[valid], mc[valid])
        result = slam.data.copy()
        result[self.cleared] = 0
        result[mr[valid], mc[valid]] = 100
        return result, int(np.count_nonzero(self.cleared)), int(np.count_nonzero(valid))


def fuse(slam, cost, map_from_cost, odom_from_map, scans,
         clear_scans=3, margin=0.12, max_range=5.0, memory=None,
         confirmation_seconds=1.0, max_gap=0.65, frame='map'):
    """Fuse one update into the persistent correction memory."""
    if memory is None:
        memory = GhostMemory()
    return memory.update(slam, cost, map_from_cost, odom_from_map, scans,
                         frame, clear_scans, confirmation_seconds,
                         max_gap, margin, max_range)


def neighbors(mask):
    """Number of occupied 8-neighbors. No wraparound on image edges."""
    padded = np.pad(mask.astype(np.uint8), 1)
    h, w = mask.shape
    return sum(padded[i:i+h, j:j+w] for i in range(3)
               for j in range(3) if (i, j) != (1, 1))


def window_count(mask, rows, cols, radius):
    """Count marked grid cells in clipped square windows via a summed area table."""
    h, w = mask.shape
    integral = np.zeros((h+1, w+1), dtype=np.int32)
    np.cumsum(mask, axis=0, dtype=np.int32, out=integral[1:, 1:])
    np.cumsum(integral, axis=1, out=integral)
    a, b = np.maximum(rows-radius, 0), np.minimum(rows+radius+1, h)
    c, d = np.maximum(cols-radius, 0), np.minimum(cols+radius+1, w)
    return integral[b, d] - integral[a, d] - integral[b, c] + integral[a, c]


class Foreground:
    """Corroborate live cells away from walls. Two different Nav2 stamps required.

    This is a display filter. Raw lethal cells are always on /fusion_live.
    """
    def __init__(self):
        self.meta = self.stamp = self.previous = self.shown = None

    def apply(self, grid, stable, live, scan, om, stamp, exclusion):
        meta = (grid.data.shape, grid.resolution, grid.origin)
        if (meta != self.meta or self.stamp is None or stamp < self.stamp
                or stamp-self.stamp > 0.65):
            self.previous = np.zeros(grid.data.shape, bool)
            self.shown = self.previous.copy()
            self.meta = meta
            self.stamp = None
        if stamp != self.stamp:
            candidate = (live == 100) & (stable == 0) & (grid.data == 0)
            rr, cc = np.nonzero(candidate)
            current = np.zeros_like(candidate)
            if rr.size:
                empty = window_count((grid.data >= 65) | (stable >= 65), rr, cc,
                                     math.ceil(exclusion/grid.resolution)) == 0
                rr, cc = rr[empty], cc[empty]
                x, y = om.forward(*grid.centers(rr, cc))
                _, hit = scan.evidence(x, y, grid.resolution,
                                       max(0.06, grid.resolution), 5.0)
                current[rr[hit], cc[hit]] = True
            # A one-cell wobble is enough to establish repeat detection.
            self.shown = current & (self.previous | (neighbors(self.previous) > 0))
            self.previous = current
            self.stamp = stamp
        result = stable.copy()
        result[self.shown & (stable == 0) & (live == 100) & (grid.data == 0)] = 100
        return result


def drift_tests():
    pose = Pose2D()
    # A 2m planar wall plus a separate chair, with a 17cm error in wall range.
    data = np.zeros((160, 160), np.int8)
    data[60:101, 120] = 100
    data[80, 100] = 100
    grid = Grid(data, .05, Pose2D(-4.025, -4.025))
    cost = Grid(np.zeros_like(data), .05, grid.origin)
    angles = np.arange(-.6, .601, .005)
    scans = [Scan(t, pose, 2.17/np.cos(angles), -.6, .005, .15, 8.)
             for t in (0., .25, .5, .75, 1.)]
    result = fuse(grid, cost, pose, pose, scans)[0]
    assert result[80, 100] == 0
    assert np.all(result[60:101, 120] == 100)
    # Genuine much larger gaps still clear when supported by valid rays.
    for scan in scans:
        scan.ranges = 3.0/np.cos(angles)
    assert fuse(grid, cost, pose, pose, scans)[0][80, 120] == 0
    # Foreground object visible at 1.5m, stray Nav2 return next to the wall.
    live = data.copy()
    live[80, 110] = live[80, 119] = 100
    fg = Foreground()
    scan = Scan(0., pose, np.array([1.5, 1.95]), 0., .01, .15, 8.)
    for stamp in (0., 0., .2):
        out = fg.apply(grid, data, live, scan, pose, stamp, .12)
        assert out[80, 119] == 0
        assert out[80, 110] == (100 if stamp else 0)
    assert fg.apply(grid, data, data, scan, pose, .4, .12)[80, 110] == 0
    assert np.all(window_count(data > 0, np.array([0, 159]), np.array([0, 159]), 2) == 0)
    print("Wall drift, foreground confirmation and disappearance tests passed.")


class WallDisplay:
    """Display-only hysteresis on successive SLAM grids, never on laser ticks.

    An established edge can move a cell for one publication and come back.
    Debounce small changes adjacent to connected edges. Keep the new raw grid
    for confirmation. Do not invent free space in previously unknown areas.
    """
    def __init__(self):
        self.meta = self.shown = self.previous = self.revision = None

    def render(self, grid, revision, cleared):
        meta = (grid.data.shape, grid.resolution, grid.origin)
        raw = grid.data
        if self.meta != meta:
            self.meta = meta
            self.shown = raw.copy()
            self.previous = raw.copy()
            self.revision = revision
        elif revision != self.revision:
            old = self.shown >= 65
            new = raw >= 65
            prior = self.previous >= 65
            # Isolated new obstacles must not be smoothed out. A change that
            # persists in two consecutive source maps is accepted.
            edge = old & (neighbors(old) >= 2)
            near_edge = neighbors(edge) > 0
            shift_in = new & ~old & near_edge & (neighbors(new) >= 2)
            shift_out = old & ~new & edge & (neighbors(new) > 0)
            hold = ((shift_in | shift_out) & (new != prior)
                    & (raw >= 0) & (self.shown >= 0))
            self.shown = np.where(hold, self.shown, raw)
            self.previous = raw.copy()
            self.revision = revision
        result = self.shown.copy()
        # A confirmed correction must take effect without waiting for a map tick.
        result[cleared & (raw >= 65)] = 0
        return result


def wall_tests():
    z = np.zeros((80, 80), np.int8)
    wall = z.copy()
    wall[10:70, 40] = 100
    wall[:, 42:] = -1
    g = Grid(wall, .05, Pose2D())
    original = wall.copy()
    vis = WallDisplay()
    blank = np.zeros_like(z, bool)
    mem = GhostMemory()
    pose = Pose2D()
    for i in range(24):
        live = z.copy()
        live[10:70, 39 if i % 2 else 42] = 100
        combined, _, _ = fuse(g, Grid(live, .05, pose), pose, pose, [], memory=mem)
        assert np.sum(combined == 100) == 120
        stable = vis.render(g, i, mem.cleared)
        np.testing.assert_array_equal(stable, original)
    # Transient one-cell lateral shifts in SLAM. Interior wall must stay put.
    shifted = Grid(np.roll(wall, -1, axis=1), .05, pose)
    for i in range(24, 36):
        view = vis.render(shifted if i % 2 == 0 else g, i, blank)
        np.testing.assert_array_equal(view[13:67, 39:41], wall[13:67, 39:41])
    vis.render(shifted, 36, blank)
    for _ in range(5):
        assert vis.render(shifted, 36, blank)[40, 40] == 100
    assert vis.render(shifted, 37, blank)[40, 39] == 100
    # A new isolated detection, a cleared cell and a real return.
    updated = Grid(wall.copy(), .05, pose)
    updated.data[4, 4] = 100
    assert vis.render(updated, 38, blank)[4, 4] == 100
    removed = blank.copy()
    removed[4, 4] = True
    assert vis.render(updated, 38, removed)[4, 4] == 0
    assert vis.render(updated, 38, blank)[4, 4] == 100
    expanded = Grid(np.pad(wall, 2, constant_values=-1), .05, Pose2D(-.1, -.1))
    np.testing.assert_array_equal(vis.render(expanded, 39, np.zeros_like(expanded.data, bool)),
                                  expanded.data)
    np.testing.assert_array_equal(g.data, original)
    print("Wall overlay, hysteresis, return and resizing tests passed.")


def self_test():
    wall_tests()
    drift_tests()
    # A rectangular room-like test. The black obstacle at x=1m is a ghost.
    slam = Grid(np.full((80, 80), -1, np.int8), 0.05, Pose2D(-2, -2))
    ghost = (40, 60)
    wall = (40, 70)
    slam.data[ghost] = slam.data[wall] = 100
    cost = Grid(np.full((80, 80), -1, np.int8), 0.05, Pose2D(-2, -2))
    cost.data[ghost] = 0
    cost.data[wall] = 100
    x, y = slam.centers(np.array([ghost[0]]), np.array([ghost[1]]))
    angle = float(np.arctan2(y, x)[0])
    def scan_at(r, i):
        return Scan(i, Pose2D(), np.array([r]), angle, 0.01, 0.15, 8.0)
    ident = Pose2D()
    scans = [scan_at(1.6, i/2) for i in range(3)]
    result, cleared, _ = fuse(slam, cost, ident, ident, scans)
    assert result[ghost] == 0 and result[wall] == 100 and cleared == 1
    assert result[0, 0] == -1 and slam.data[ghost] == 100
    assert fuse(slam, cost, ident, ident, scans[:2])[0][ghost] == 100
    assert fuse(slam, cost, ident, ident, [scan_at(1.6, 0), scan_at(1.6, 0.5), scan_at(1.6, 1), scan_at(float(np.hypot(x, y)[0]), 1.2)])[0][ghost] == 100
    assert fuse(slam, cost, ident, ident, [scan_at(np.inf, i) for i in range(3)])[0][ghost] == 100
    cost.data[ghost] = -1
    assert fuse(slam, cost, ident, ident, scans)[0][ghost] == 100
    cost.data[ghost] = 100
    slam.data[ghost] = 0
    assert fuse(slam, cost, ident, ident, scans)[0][ghost] == 100
    # Validate rotated/translated grids and coordinate frame alignment.
    transformed = Pose2D(0.4, -0.6, 0.7)
    ax, ay = transformed.forward(x, y)
    bx, by = transformed.inverse(ax, ay)
    np.testing.assert_allclose(bx, x)
    np.testing.assert_allclose(by, y)
    cost2 = Grid(np.full((80, 80), -1, np.int8), 0.05, Pose2D(-2, -2))
    cost2.data[ghost] = 0
    slam2 = Grid(np.full((160, 160), -1, np.int8), 0.05, Pose2D(-4, -4))
    rr, cc, valid = slam2.indices(ax, ay)
    assert valid[0]
    slam2.data[rr, cc] = 100
    slam2.origin = Pose2D(*transformed.forward(-2.0, -2.0), transformed.yaw)
    slam2.data = np.full((80, 80), -1, np.int8)
    slam2.data[ghost] = 100
    inv_origin = transformed.inverse(0.0, 0.0)
    odom_from_rotated = Pose2D(*inv_origin, -transformed.yaw)
    assert fuse(slam2, cost2, transformed, odom_from_rotated, scans)[0][ghost] == 0
    # Exact round-trip through a rotated grid origin.
    rotated = Grid(np.arange(16, dtype=np.int8).reshape(4, 4), 0.05, transformed)
    r, c = np.indices((4, 4))
    gx, gy = rotated.centers(r, c)
    np.testing.assert_array_equal(rotated.sample(gx, gy), rotated.data)
    # Straight translation between map and odom, including different origins.
    shifted = Pose2D(1.0, 0.0)
    slam3 = Grid(slam.data.copy(), 0.05, Pose2D(-1, -2))
    slam3.data[ghost] = 100
    assert fuse(slam3, cost2, shifted, Pose2D(-1, 0), scans)[0][ghost] == 0
    # Simulate chair removal, leaving the room, and an obstacle returning.
    slam.data[ghost] = 100
    cost.data[ghost] = 0
    memory = GhostMemory()
    def update(sc, c=cost, g=slam, pose=ident):
        return fuse(g, c, ident, pose, sc, memory=memory)[0]
    assert update([scan_at(1.6, 0), scan_at(1.6, 0.4), scan_at(1.6, 0.8)])[ghost] == 100
    assert update([scan_at(1.6, 0.8)])[ghost] == 100  # repeated publication
    assert update([scan_at(1.6, 1.0)])[ghost] == 0
    outside = Grid(np.full((80, 80), -1, np.int8), 0.05, Pose2D(20, 20))
    assert update([], outside)[ghost] == 0  # leave the costmap's rolling window
    other_room = Scan(20.0, Pose2D(20, 20), np.array([2.0]), 0.0, 0.01, 0.15, 8.0)
    assert update([other_room], outside)[ghost] == 0
    assert update([other_room], outside)[wall] == 100
    assert update([scan_at(float(np.hypot(x, y)[0]), 21.0)])[ghost] == 100
    # A long observation gap does not count as continuous confirmation.
    assert update([scan_at(1.6, 22.0), scan_at(1.6, 24.0), scan_at(1.6, 24.4)])[ghost] == 100
    assert update([scan_at(1.6, 24.8), scan_at(1.6, 25.0)])[ghost] == 0
    # Grid growth shifts indices while retaining the same world-coordinate correction.
    expanded = Grid(np.pad(slam.data, ((2, 3), (4, 5)), constant_values=-1),
                    slam.resolution, Pose2D(-2.2, -2.1))
    assert update([], outside, expanded)[ghost[0]+2, ghost[1]+4] == 0
    # A large map correction invalidates the old correction safely.
    assert update([], outside, expanded, Pose2D(0.5, 0, 0))[ghost[0]+2, ghost[1]+4] == 100
    # A nearer object occludes the old chair location; it must not be cleared.
    fresh = GhostMemory()
    assert fuse(slam, cost, ident, ident, [scan_at(0.4, i/2) for i in range(3)],
                memory=fresh)[0][ghost] == 100
    # Independent wall cells and unknown pixels remain untouched.
    assert slam.data[ghost] == 100 and slam.data[wall] == 100 and slam.data[0, 0] == -1
    # A second, nearby beam hits a thin obstacle while the center beam
    # passes it. The nearest-beam version erased this obstacle.
    mixed = [Scan(t, ident, np.array([2.0, float(np.hypot(x, y)[0])]), angle, .015, .15, 8.)
             for t in (0., .5, 1.)]
    assert fuse(slam, cost, ident, ident, mixed)[0][ghost] == 100
    # Repeated publishing and duplicate sensor timestamps cannot add votes.
    assert fuse(slam, cost, ident, ident, scans[:1]*8)[0][ghost] == 100
    # Last beam points at the cell only after motion compensation.
    moving = Scan(1., ident, np.array([np.nan, 2.0]), angle-.11, .01,
                  .15, 8., Pose2D(0., 0., .1))
    assert moving.evidence(x, y, .05, .12, 5.)[0][0]
    moving.end_pose = Pose2D(0., 0., .5)
    assert not moving.evidence(x, y, .05, .12, 5.)[0][0]
    # Out-of-order scans and stale Nav2 receipts cannot confirm a change.
    assert not matches_cost(1., 1.6, .35)
    assert matches_cost(1., 1.2, .35)
    # Reproducible two-beam boundary sweep. Nav2 reports free in both
    # cases. Only the second range distinguishes a thin target from a gap.
    scene = Grid(np.zeros((240, 240), np.int8), .05, Pose2D(-6.025, -6.025))
    local = Grid(scene.data.copy(), .05, scene.origin)
    scene.data[120, 140] = 100
    for angle_step in np.linspace(.005, .04, 36):
        for neighbor, expected in [(1., 100), (2., 0)]:
            series = [Scan(t, ident, np.array([2., neighbor]), 0., angle_step,
                           .15, 8.) for t in (0., .5, 1.)]
            assert fuse(scene, local, ident, ident, series)[0][120, 140] == expected
    print('72 synthetic beam boundary checks passed.')
    print('All geometry, one-second confirmation and persistent clearing tests passed.')


def matches_cost(scan_end, cost_stamp, tolerance):
    return abs(scan_end-cost_stamp) <= tolerance


def main():
    # Keep the algorithm importable even on a machine without ROS.
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.duration import Duration
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           qos_profile_sensor_data)
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener, TransformException
    from array import array

    class MapFusion(Node):
        def __init__(self):
            super().__init__('map_fusion')
            defaults = {
                'map_topic': '/map', 'costmap_topic': '/costmap',
                'scan_topic': '/scan', 'output_topic': '/corrected_map',
                'odom_frame': 'odom', 'clear_scans': 3, 'pair_tolerance': 0.35,
                'confirmation_seconds': 1.0, 'max_evidence_gap': 0.65,
                'scan_interval': 0.10, 'max_scan_age': 1.0,
                'max_costmap_age': 1.5, 'clearance_margin': 0.12,
                'max_clear_range': 5.0, 'publish_hz': 10.0,
                'live_topic': '/fusion_live', 'wall_hold': True,
                'foreground': True, 'wall_exclusion': 0.12,
            }
            for key, value in defaults.items():
                self.declare_parameter(key, value)
            self.cfg = {k: self.get_parameter(k).value for k in defaults}
            p = self.cfg
            if len({p['map_topic'], p['costmap_topic'], p['output_topic'], p['live_topic']}) != 4:
                raise ValueError('Map, costmap and output topics must be different')
            if p['clear_scans'] < 1 or any(p[k] <= 0 for k in (
                    'wall_exclusion', 'pair_tolerance', 'confirmation_seconds', 'max_evidence_gap', 'scan_interval', 'max_scan_age',
                    'max_costmap_age', 'clearance_margin', 'max_clear_range', 'publish_hz')):
                raise ValueError('Counts, durations, distances and frequencies must be positive')
            if p['max_evidence_gap'] < p['scan_interval']:
                raise ValueError('Evidence gap must accommodate scan interval')

            # Latched/transient-local map allows us to join an existing SLAM session.
            map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            # Volatile best-effort requests are compatible with either reliable
            # or best-effort Nav2 publishers; full grids must be sent frequently.
            live_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                  durability=DurabilityPolicy.VOLATILE)
            self.pub = self.create_publisher(OccupancyGrid, p['output_topic'], map_qos)
            self.live_pub = self.create_publisher(OccupancyGrid, p['live_topic'], map_qos)
            self.display = WallDisplay()
            self.foreground = Foreground()
            self.revision = 0
            self.last_map_stamp = None
            self.map_sub = self.create_subscription(OccupancyGrid, p['map_topic'], self.on_map, map_qos)
            self.cost_sub = self.create_subscription(OccupancyGrid, p['costmap_topic'], self.on_cost, live_qos)
            self.scan_sub = self.create_subscription(LaserScan, p['scan_topic'], self.on_scan, qos_profile_sensor_data)
            self.tf = Buffer(cache_time=Duration(seconds=10.0))
            self.listener = TransformListener(self.tf, self)
            self.map_msg = self.map_grid = self.cost_msg = self.cost_grid = None
            self.cost_received = 0.0
            self.pending = deque(maxlen=20)
            self.costs = deque(maxlen=12)
            self.last_output = None
            self.last_clock = None
            self.last_pair = -1e9
            self.memory = GhostMemory()
            self.last_scan_stamp = -1
            self.last_good_scan = -1e9
            self.last_log = -1e9
            self.create_timer(0.05, self.process_scans)
            self.create_timer(1.0/p['publish_hz'], self.publish_map)
            self.get_logger().info(f"Waiting for {p['map_topic']}, {p['costmap_topic']} and {p['scan_topic']}; output {p['output_topic']}")

        def status(self, message):
            if time.monotonic()-self.last_log >= 3:
                self.get_logger().info(message)
                self.last_log = time.monotonic()

        def on_map(self, msg):
            try:
                grid = Grid.from_msg(msg)
                stamp = Time.from_msg(msg.header.stamp).nanoseconds
                # an older stamp means SLAM restarted, so it's a different map
                restarted = self.last_map_stamp is not None and 0 < stamp < self.last_map_stamp
                if restarted or (self.map_msg is not None
                                 and msg.header.frame_id != self.map_msg.header.frame_id):
                    self.pending.clear()
                    self.costs.clear()
                    self.memory = GhostMemory()
                    self.last_output = None
                    self.display = WallDisplay()
                    self.foreground = Foreground()
                    self.last_map_stamp = None
                if stamp != self.last_map_stamp or stamp == 0:
                    self.revision += 1
                self.last_map_stamp = stamp
                self.map_msg, self.map_grid = msg, grid
            except ValueError as exc:
                self.get_logger().warning(f'Ignoring malformed SLAM map: {exc}')

        def on_cost(self, msg):
            try:
                grid = Grid.from_msg(msg)
                self.cost_msg, self.cost_grid = msg, grid
                self.cost_received = time.monotonic()
                self.costs.append((Time.from_msg(msg.header.stamp).nanoseconds/1e9,
                                   msg.header.frame_id, grid, self.cost_received))
            except ValueError as exc:
                self.get_logger().warning(f'Ignoring malformed costmap: {exc}')

        def on_scan(self, msg):
            received = time.monotonic()
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            if stamp <= 0 or stamp <= self.last_scan_stamp:
                return  # never count a duplicate or unstamped scan as new evidence
            if stamp > self.get_clock().now().nanoseconds + 200_000_000:
                self.status('Ignoring a scan from the future. Check the clocks.')
                return  # remembering this stamp would block every real scan after it
            self.last_scan_stamp = stamp
            self.pending.append((received, msg))

        def lookup(self, target, source, stamp=None):
            if target == source:
                return Pose2D()
            t = self.tf.lookup_transform(target, source, Time() if stamp is None else stamp).transform
            return Pose2D(t.translation.x, t.translation.y, yaw(t.rotation))

        def fresh_stamp(self, msg, limit):
            ns = Time.from_msg(msg.header.stamp).nanoseconds
            age = (self.get_clock().now().nanoseconds-ns)/1e9
            return ns > 0 and -0.2 <= age <= limit

        def process_scans(self):
            p = self.cfg
            now = time.monotonic()
            clock = self.get_clock().now().nanoseconds
            if self.last_clock is not None and clock < self.last_clock:
                self.pending.clear()
                self.costs.clear()
                self.memory = GhostMemory()
                self.display = WallDisplay()
                self.foreground = Foreground()
                self.map_msg = self.map_grid = None
                self.last_scan_stamp = -1
                self.last_good_scan = -1e9
                self.last_output = None
            self.last_clock = clock
            if self.map_grid is None or not self.costs:
                return
            # Limit work per callback so TF and grid subscriptions can run.
            for _ in range(min(2, len(self.pending))):
                arrival, msg = self.pending[0]
                start = Time.from_msg(msg.header.stamp)
                t = start.nanoseconds/1e9
                span = msg.time_increment * (len(msg.ranges)-1)
                if (now-arrival > p['max_scan_age'] or not self.fresh_stamp(msg, p['max_scan_age'])
                        or t-self.last_good_scan < p['scan_interval']-1e-7
                        or not len(msg.ranges) or not math.isfinite(span) or span < 0
                        or not math.isfinite(msg.angle_min) or not msg.angle_increment
                        or not math.isfinite(msg.angle_increment)):
                    self.pending.popleft()
                    continue
                # Associate each sensor sweep with a close full grid. Prefer
                # a grid published after the sweep, allowing for Nav2 latency.
                end = t + span
                choices = [c for c in self.costs if now-c[3] <= p['max_costmap_age']
                           and -0.2 <= clock/1e9-c[0] <= p['max_costmap_age']
                           and matches_cost(end, c[0], p['pair_tolerance'])]
                if not choices:
                    if min(c[0] for c in self.costs) > end+p['pair_tolerance']:
                        self.pending.popleft()
                        continue
                    self.status('Waiting for time-matched /costmap and /scan')
                    return
                after = [c for c in choices if c[0] >= end]
                if not after and now-arrival < 0.22:
                    return
                stamp, cf, cost, _ = min(after or choices, key=lambda c: abs(c[0]-end))
                frame = self.map_msg.header.frame_id
                try:
                    pose = self.lookup(p['odom_frame'], msg.header.frame_id, start)
                    finish = start + Duration(seconds=span)
                    last = self.lookup(p['odom_frame'], msg.header.frame_id, finish) if span else pose
                    # A single map/odom transform and its exact inverse keep
                    # both projections consistent through pose corrections.
                    om = self.lookup(p['odom_frame'], frame, finish)
                    mc = (Pose2D(*om.inverse(0., 0.), -om.yaw)
                          if cf == p['odom_frame'] else self.lookup(frame, cf, finish))
                except TransformException as exc:
                    self.status(f'Waiting for timestamped TF: {exc}')
                    return
                self.pending.popleft()
                scan = Scan(t, pose, np.asarray(msg.ranges, dtype=float),
                            msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, last)
                result, count, marked = fuse(
                    self.map_grid, cost, mc, om, [scan], p['clear_scans'],
                    p['clearance_margin'], p['max_clear_range'], self.memory,
                    p['confirmation_seconds'], p['max_evidence_gap'], frame)
                if p['wall_hold']:
                    stable = self.display.render(self.map_grid, self.revision, self.memory.cleared)
                else:
                    stable = self.map_grid.data.copy()
                    stable[self.memory.cleared] = 0
                if p['foreground']:
                    stable = self.foreground.apply(self.map_grid, stable, result,
                                                   scan, om, stamp, p['wall_exclusion'])
                # Keep grid metadata and both outputs from the same callback.
                self.last_output = (stable, result, self.map_msg)
                self.last_good_scan = t
                self.last_pair = arrival
                self.status(f'Fused map v3: {count} cleared, {marked} live cells, '
                            f'grid offset {1000*(stamp-end):+.0f} ms')

        def publish_map(self):
            if self.map_msg is None:
                self.status('Waiting for SLAM map')
                return
            now = time.monotonic()
            if (now-self.last_pair > self.cfg['max_scan_age'] or
                    now-self.cost_received > self.cfg['max_costmap_age']):
                self.last_output = None
                self.status('Live fusion stale. Showing original SLAM map.')
            if self.last_output is None and now-self.last_pair <= self.cfg['max_scan_age']:
                return  # wait for the first matching sweep of a new map revision
            if self.last_output is None:
                stable = live = self.map_grid.data
                source = self.map_msg
            else:
                stable, live, source = self.last_output
            stamp = self.get_clock().now().to_msg()
            for pub, data in ((self.pub, stable), (self.live_pub, live)):
                out = OccupancyGrid()
                out.info = source.info
                out.header.frame_id = source.header.frame_id
                out.header.stamp = stamp
                out.data = array('b', data.tobytes())
                pub.publish(out)

    rclpy.init()
    node = None
    try:
        node = MapFusion()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    if '--self-test' in sys.argv:
        self_test()
    else:
        main()
