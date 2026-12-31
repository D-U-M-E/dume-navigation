#!/usr/bin/env python3
"""D.U.M.E. IMU: keeps the map steady when the LiDAR tilts, and helps it know which way it turned.

The MPU6050 has to be fixed to the same plate as the LiDAR, so they tilt together.
Its X arrow points to the LiDAR's motor end (the narrow end).

Getting:  /scan_raw   from the LiDAR
          the MPU6050, through the Arduino's USB
Sending:  /scan       only level scans, straightened. SLAM, Nav2 and fusion use this one
          /odom       where it is: turning from the gyroscope, and moving from fitting each scan
                      onto the walls it already saw. Also odom -> base_footprint. (Replaces RF2O)
          /imu/data   the IMU, lined up with the LiDAR
          /localization_health  JSON. "ok" is only true when the position can be trusted. Anything
                      that drives MUST check it: the other topics can look fine while it's lost
          /lidar_tilt degrees away from how it was at the start

Nearly level: scans go through. A small tilt: they're straightened. More than that: the map is
frozen until it's level again. To save what level is, put it on a flat table and run:
python3 imu_node.py --level /dev/ttyACM0      Without that, it's however it was at the start.
Cheap sensors can be off by a lot, so measure yours once:  python3 imu_node.py --calibrate /dev/ttyACM0
If the IMU gets unplugged or stuck, the map freezes. (allow_without_imu:=true maps anyway, without
tilt protection, but then "ok" stays false.)"""
import collections
import functools
import json
import math
import os
import re
import select
import sys
import termios
import threading
import time

import numpy as np

G = 9.80665
ACCEL = G / 8192                    # raw numbers to m/s2 (4 g setting)
GYRO = math.radians(1 / 65.5)       # raw numbers to rad/s (500 degrees/s setting)

GOOD_FIT = 0.3          # 0 to 1. A scan has to fit the known walls this well to go on the map
IMU_DELAY = 0.007       # seconds between something happening and its reading getting here
FREEZE = 8.0            # degrees. More than this freezes the map
FAST = 30.0             # degrees a second. Tilting faster than this blurs the scan, so freeze
SETTLE = 0.4            # seconds it must stay level before mapping starts again
HEIGHT = 0.25           # metres. When tilted, drop points this far above or below the LiDAR
TRUST_GRAVITY = 8.0     # seconds. Higher = calmer when the chair speeds up, slower to correct
SAVED = os.path.expanduser("~/.dume_imu.json")      # what --calibrate measured
IMU_LOST = 0.5          # seconds without the IMU before it counts as unplugged


def unit(v):
    return v / np.linalg.norm(v)


def parse(line):
    """One line from the Arduino: (microseconds, acceleration, turning), or None if it's damaged."""
    m = re.fullmatch(rb"\$(I,(\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+))\*([0-9A-F]{2})", line.strip())
    if not m:
        return None
    check = 0
    for byte in m[1]:
        check ^= byte
    if check != int(m[9], 16):
        return None
    n = [int(x) for x in m.groups()[1:8]]
    if n[0] > 0xFFFFFFFF or any(not -32768 <= x <= 32767 for x in n[1:]):
        return None
    return n[0], np.array(n[1:4]) * ACCEL, np.array(n[4:7]) * GYRO


class Attitude:
    """Works out which way is up, and how far it has turned, from the raw sensor."""
    STILL_TIME = 3.0

    def __init__(self, imu_yaw=0.0, offset=(0.0, 0.0, 0.0), level=None, front=None):
        self.imu_yaw = math.radians(imu_yaw)
        self.offset = np.array(offset, float)       # how far off the accelerometer is, in m/s2
        self.level = None if level is None else unit(np.array(level, float))    # which way is up on a flat table
        self.front = None if front is None else np.array(front, float)      # which way the LiDAR's motor is
        self.start = []             # readings while it finds out what level is
        self.ready = False
        self.recent = collections.deque(maxlen=100)
        self.last_us = None
        self.yaw = 0.0
        self.same, self.same_gyro, self.previous = 0, 0, None
        self.fault, self.good = None, 0         # what's wrong with the sensor, if anything
        self.gaps = 0                           # times it may have turned without the gyro noticing
        self.settle = 0.0                       # seconds left after a gap before "up" can be trusted

    def check(self, acc, gyro):
        """Finds a sensor that sends numbers but isn't measuring. A real one always wobbles a bit."""
        both = (*acc, *gyro)
        if self.previous is not None:
            self.same = self.same + 1 if both == self.previous else 0
            self.same_gyro = self.same_gyro + 1 if both[3:] == self.previous[3:] else 0
        self.previous = both
        bad = ("the IMU is stuck, it keeps sending the same numbers" if self.same >= 15 or self.same_gyro >= 60 else
               "the IMU feels no gravity" if np.linalg.norm(acc - self.offset) < 0.3 * G else
               "the IMU is turning or shaking faster than it can measure"
               if np.abs(gyro).max() > 32700 * GYRO or np.abs(acc).max() > 32700 * ACCEL else None)
        self.good = 0 if bad else self.good + 1
        self.fault = bad or (self.fault if self.good < 50 else None)
        return self.fault

    def calibrate(self, acc, gyro):
        acc = acc - self.offset
        self.start.append((acc, gyro))
        need = int(self.STILL_TIME * 100)
        if len(self.start) < need:
            return None
        a, g = (np.array(x) for x in zip(*self.start[-need:]))
        self.start = self.start[-need:]
        if g.std(0).max() > math.radians(0.6) or a.std(0).max() > 0.35:
            self.start = self.start[need // 3:]
            return "Keep the LiDAR still for 3 seconds..."
        gravity = a.mean(0)
        if not 0.8 * G < np.linalg.norm(gravity) < 1.2 * G or np.abs(g.mean(0)).max() > math.radians(20):
            self.start = []
            return (f"The accelerometer feels {np.linalg.norm(gravity) / G:.2f} g instead of 1. "
                    f"Stop this and run: python3 imu_node.py --calibrate PORT")
        self.bias = g.mean(0)
        self.scale = G / np.linalg.norm(gravity)
        now = unit(gravity)
        up = now if self.level is None else self.level
        # turn the sensor's axes into the LiDAR's: up is up, and the X arrow is the LiDAR's X
        x = np.array([1.0, 0, 0]) if self.front is None else self.front
        x = x - (x @ up) * up
        if np.linalg.norm(x) < 0.5:
            self.start = []
            return "Lay the IMU flat. Its X arrow must point sideways, not up or down."
        x = unit(x)
        axes = np.array([x, np.cross(up, x), up])
        c, s = math.cos(self.imu_yaw), math.sin(self.imu_yaw)
        self.to_lidar = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ axes
        self.up = unit(self.to_lidar @ now)
        self.ready = True
        return None

    def update(self, us, acc, gyro):
        """Returns (up, how fast it's tilting in rad/s, turning in rad/s, acceleration, gyro)."""
        gone = self.last_us is not None
        step = 0.0 if self.last_us is None else ((us - self.last_us) & 0xFFFFFFFF) / 1e6
        self.last_us = us
        self.recent.append(gyro)
        acc, gyro = self.to_lidar @ (acc - self.offset) * self.scale, self.to_lidar @ (gyro - self.bias)
        size = np.linalg.norm(acc)
        if not 0 < step < 0.5:              # just started, or it got plugged back in
            self.settle, step = 3.0 if gone else 0.0, 0.0
        if gone and not 0 < step < 0.1:
            self.gaps += 1
        self.settle = max(0.0, self.settle - step)
        self.up = unit(self.up - np.cross(gyro, self.up) * step)
        if abs(size - G) < 0.08 * G:        # only believe gravity when nothing else is pushing it
            self.up = unit(self.up + (acc / size - self.up) * step / (0.6 if self.settle else TRUST_GRAVITY))
        turning = float(gyro @ self.up)
        self.yaw += turning * step
        tilting = float(np.linalg.norm(gyro - turning * self.up))
        # the gyro slowly drifts as it warms up, so correct it whenever nothing moves
        if len(self.recent) == 100 and us // 10000 % 50 == 0:
            r = np.array(self.recent)
            off = r.mean(0) - self.bias
            if r.std(0).max() < math.radians(0.2) and np.abs(off).max() < math.radians(0.4):
                # only for tilting. A slow turn looks the same as drift, so the LiDAR decides that one
                up = self.to_lidar.T @ self.up
                self.bias = self.bias + 0.2 * (off - (off @ up) * up)
        return self.up, tilting, turning, acc, gyro

    def correct_turning(self, rate):
        """The LiDAR says the gyro drifts by this many rad/s."""
        self.bias = self.bias - self.to_lidar.T @ (self.up * float(np.clip(rate, -0.002, 0.002)))


def straighten(ranges, angle_min, step, ups, turns, moved=(0.0, 0.0)):
    """Where the points would be if the LiDAR had been level and hadn't turned during the scan.
    ups: which way was up at each point (n x 3). turns: how far it had turned at each point.
    moved: the same for moving, in metres.
    Anything it can't be sure of becomes NaN, which means "don't know": points too high or low, and
    directions where nothing came back. The LiDAR says the same for glass, black things and a
    covered lens as for open space, so that can never count as free."""
    r = np.asarray(ranges, float)
    n = r.size
    angle = angle_min + step * np.arange(n)
    x, y = np.cos(angle), np.sin(angle)
    ux, uy, uz = np.asarray(ups, float).T
    # the shortest turn that puts "up" back at the top
    along = ux * x + uy * y
    px, py = x - ux * along / (1 + uz), y - uy * along / (1 + uz)
    out = np.full(n, np.nan)
    good = np.isfinite(r) & (r > 0)
    good[good] = np.abs(along[good] * r[good]) < HEIGHT
    away = np.where(np.isfinite(r), r, 1e3)
    c, s = np.cos(turns), np.sin(turns)
    fx, fy = (c * px - s * py) * away + moved[0], (s * px + c * py) * away + moved[1]
    flat = np.hypot(fx, fy)
    where = np.round((np.arctan2(fy, fx) - angle_min) / step).astype(int)
    if abs(abs(step) * n - 2 * math.pi) < 3 * abs(step):
        where %= max(1, round(2 * math.pi / abs(step)))
    good &= (where >= 0) & (where < n)
    order = np.flatnonzero(good)
    order = order[np.argsort(-flat[order])]     # the closest one wins
    out[where[order]] = flat[order]
    return out


class Gate:
    """Decides if a scan can be used, or if the map has to freeze."""

    def __init__(self):
        self.bad_until = -1e9
        self.frozen = False

    def decide(self, tilt, speed, now):
        if not (tilt <= FREEZE and speed <= FAST):      # also when they aren't numbers
            self.bad_until = now + SETTLE
        self.frozen = now < self.bad_until
        return not self.frozen


class Position:
    """Works out where the LiDAR is by sliding each scan over the walls it already saw, until it
    fits best. The gyroscope already knows the turning, so it only has to find x and y."""
    CELL, SIZE = 0.05, 800          # metres, cells: a 40 m square that moves along
    CLOSE = 0.6                     # metres. Closer than this is often whoever's carrying it

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.vx = self.vy = self.spin = 0.0
        self.steady = np.zeros(2)
        self.t = None
        self.last_turned = 0.0
        self.walls = np.zeros((self.SIZE, self.SIZE), np.float32)      # 1 = wall, fading to 0 around it
        self.left = self.bottom = -self.SIZE * self.CELL / 2
        self.saved = None               # where it was when it last remembered walls
        self.quality = 1.0
        self.usual = 0.7                # how well scans normally fit
        self.saw_nothing = False
        self.yaw_unknown = False        # the gyro was gone for a bit, so it could face any way
        self.unsure = False             # the walls look the same if it slides along, like in a hallway
        self.yaw_error = 0.0            # rad/s the gyro and the LiDAR disagree
        self.bad_since = None
        self.jumps = 0
        self.lost = None                # (since when, how long it couldn't see) while it isn't sure
        k = np.arange(-4, 5)
        self.around = np.array(np.meshgrid(k, k)).reshape(2, -1)

    def speed_for_scan(self):
        """How fast it moves, for straightening a scan. Smooth, and zero when it's barely moving:
        a wrong speed stretches the scan, which moves the position, which gives a worse speed. That
        flipped back and forth forever and drew walls twice."""
        return tuple(self.steady) if np.hypot(*self.steady) > 0.08 else (0.0, 0.0)

    def points(self, ranges, angle_min, step):
        r = np.asarray(ranges, float)
        a = angle_min + step * np.arange(r.size)
        ok = np.isfinite(r) & (r > self.CLOSE) & (r < 12)
        return np.stack([np.cos(a[ok]), np.sin(a[ok])]) * r[ok]

    @staticmethod
    def turn(p, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack([c * p[0] - s * p[1], s * p[0] + c * p[1]])

    def fit(self, p, xs, ys):
        """How well the points land on walls, from 0 to 1, for every x and y to try."""
        gx = (p[0] + xs[:, None] - self.left) / self.CELL - 0.5
        gy = (p[1] + ys[:, None] - self.bottom) / self.CELL - 0.5
        ix, iy = np.floor(gx).astype(int), np.floor(gy).astype(int)
        fx, fy = gx - ix, gy - iy
        inside = (ix >= 0) & (iy >= 0) & (ix < self.SIZE - 1) & (iy < self.SIZE - 1)
        ix, iy, w = np.where(inside, ix, 0), np.where(inside, iy, 0), self.walls
        v = ((w[iy, ix] * (1 - fx) + w[iy, ix + 1] * fx) * (1 - fy)
             + (w[iy + 1, ix] * (1 - fx) + w[iy + 1, ix + 1] * fx) * fy)
        return (v * inside).mean(1)

    def search(self, p, x, y, reach, step, pull=0.0):
        k = np.arange(-round(reach / step), round(reach / step) + 1) * step
        dx, dy = (g.ravel() for g in np.meshgrid(k, k))
        score = self.fit(p, x + dx, y + dy) - pull * np.hypot(dx, dy)
        best = int(np.argmax(score))
        return float(score[best]), x + dx[best], y + dy[best]

    def update(self, t, ranges, angle_min, step, turned, frozen_for):
        """turned: how far the gyro says it has turned in total, or None without the IMU.
        frozen_for: seconds the map was just frozen, or 0"""
        p = self.points(ranges, angle_min, step)
        gap = 0.0 if self.t is None else min(t - self.t, 1.0)
        self.t = t
        guess = self.yaw + (self.spin * gap if turned is None else turned - self.last_turned)
        if turned is not None:
            self.last_turned = turned
        x, y = self.x, self.y
        if not frozen_for:              # it probably kept moving like before
            x, y = x + 0.8 * self.vx * gap, y + 0.8 * self.vy * gap
        if p.shape[1] < 40:             # covered, or nothing in reach: it can't know if it moved
            self.yaw, self.vx, self.vy, self.quality = math.remainder(guess, 2 * math.pi), 0.0, 0.0, 0.0
            self.steady[:] = 0
            self.lost = self.lost or (t, gap)
            self.saw_nothing = True
            return
        self.saw_nothing = False
        if self.saved is None:
            self.yaw, self.lost, self.quality = guess, None, 1.0
            self.remember(p)
            return
        few = p[:, ::max(1, p.shape[1] // 200)]
        if frozen_for:
            self.lost = (t, frozen_for + (t - self.lost[0] + self.lost[1] if self.lost else 0.0))
        if self.yaw_unknown and not self.lost:
            self.lost = (t, gap)
        if self.lost and turned is not None:
            found = self.find_every_way(t, few) if self.yaw_unknown else \
                guess if self.find_again(t, few, guess) else None
            if found is None:
                self.yaw, self.vx, self.vy, self.quality = math.remainder(guess, 2 * math.pi), 0.0, 0.0, 0.0
                self.steady[:] = 0
                return
            guess = found
            x, y = self.x, self.y
        reach = 0.2
        tries = [0.0] if turned is not None else np.radians(np.arange(-14, 15, 2))
        _, yaw, x, y = max((lambda f, w: (f[0], w, f[1], f[2]))(
            self.search(self.turn(few, guess + d), x, y, reach, 0.05, 0.05), guess + d) for d in tries)
        # then more and more precisely. A little turning too, because the gyro drifts slowly. The last
        # step has to be this small, or a slow drift stays too small to notice and still adds up
        for angle, near, small in ((0.8, 0.04, 0.02), (0.4, 0.015, 0.005), (0.1, 0.005, 0.005)):
            _, yaw, x, y = max((lambda f, w: (f[0], w, f[1], f[2]))(
                self.search(self.turn(few, yaw + math.radians(d)), x, y, near, small), yaw + math.radians(d))
                for d in (-angle, 0.0, angle))
        k = np.radians(np.arange(0, 360, 45))
        all_of_it = self.turn(p, yaw)
        self.quality = float(self.fit(all_of_it, np.array([x]), np.array([y]))[0])
        sliding = self.fit(all_of_it, x + 0.2 * np.cos(k), y + 0.2 * np.sin(k))
        self.unsure = bool(sliding.max() > 0.85 * self.quality)
        if self.quality < 0.25:         # it doesn't fit anywhere, so trust the guess for a moment
            x, y, yaw = self.x, self.y, guess
            self.bad_since = self.bad_since or t
            if t - self.bad_since > 1.0:
                self.lost, self.bad_since = (t, 1.0), None
        else:
            self.bad_since = None
            if turned is None and self.quality > 0.5:
                self.lost = None
        if gap > 0 and turned is not None:
            self.yaw_error += 0.1 * ((yaw - guess) / gap - self.yaw_error)
        if turned is not None:
            yaw = guess + 0.3 * (yaw - guess)
        if gap > 0:
            self.vx, self.vy = (x - self.x) / gap, (y - self.y) / gap
            self.steady += 0.35 * (np.array([self.vx, self.vy]) - self.steady)
            self.spin = math.remainder(yaw - self.yaw, 2 * math.pi) / gap
        if self.quality > 0.4:
            self.usual = 0.97 * self.usual + 0.03 * self.quality
        self.x, self.y, self.yaw = float(x), float(y), math.remainder(yaw, 2 * math.pi)
        now = (self.x, self.y, self.yaw, t)
        old = self.saved
        if (old is None or math.hypot(now[0] - old[0], now[1] - old[1]) > 0.1 or t - old[3] > 1.0
                or abs(math.remainder(now[2] - old[2], 2 * math.pi)) > 0.15):
            if self.quality > 0.4:      # never learn walls from a place it isn't sure about
                self.remember(p)

    def find_again(self, t, p, yaw):
        """After the map was frozen: looks around for where it is now. Only says yes if one spot
        is clearly the best, because two parts of a room can look alike. Otherwise it stays lost:
        take it back to where the map was, or start again."""
        since, blind = self.lost
        reach = min(2.0, 0.3 + 0.6 * (blind + t - since))
        k = np.arange(-round(reach / 0.05), round(reach / 0.05) + 1) * 0.05
        dx, dy = (g.ravel() for g in np.meshgrid(k, k))
        away = np.hypot(dx, dy)
        q = self.turn(p[:, ::2], yaw)
        score = self.fit(q, self.x + dx, self.y + dy) - 0.03 * away
        best = int(np.argmax(score))
        other = score[np.hypot(dx - dx[best], dy - dy[best]) > 0.3].max(initial=0.0)
        if not (score[best] > max(0.45, 0.7 * self.usual) and score[best] - other > 0.12 * self.usual):
            return False
        self.jumps += 1
        self.x, self.y, self.lost = self.x + dx[best], self.y + dy[best], None
        self.vx = self.vy = 0.0
        self.steady[:] = 0
        return True

    def find_every_way(self, t, p):
        """The same, but it could also have turned. Returns which way it faces, or None. In a plain
        rectangle two ways look the same, so then it says it doesn't know."""
        since, blind = self.lost
        reach = min(1.0, 0.3 + 0.6 * (blind + t - since))
        q = p[:, ::max(1, p.shape[1] // 70)]
        ways = []
        for yaw in np.radians(np.arange(0, 360, 3)):
            f, x, y = self.search(self.turn(q, yaw), self.x, self.y, reach, 0.1)
            ways.append((f, yaw, x, y))
        ways.sort(key=lambda w: -w[0])
        best = []
        for _, yaw, x, y in ways:           # look closer at the best few that really differ
            if all(abs(math.remainder(yaw - b, 2 * math.pi)) > 0.2 for _, b, *_ in best):
                best.append(max((lambda f, w: (f[0], w, f[1], f[2]))(
                    self.search(self.turn(p[:, ::2], yaw + d), x, y, 0.1, 0.05), yaw + d) for d in np.radians(np.arange(-3, 3.1, 0.75))))
            if len(best) == 5:
                break
        best.sort(key=lambda w: -w[0])
        if best[0][0] < max(0.45, 0.7 * self.usual) or best[0][0] - best[1][0] < 0.15 * self.usual:
            return None
        _, yaw, x, y = best[0]
        self.x, self.y = float(x), float(y)
        if not self.find_again(t, p, yaw):  # and only one spot in the room can fit
            return None
        self.yaw_unknown = False
        return float(yaw)

    def remember(self, p):
        """Adds what it sees now to the walls. Old ones fade slowly, so moved things disappear."""
        self.saved = (self.x, self.y, self.yaw, self.t)
        half = self.SIZE * self.CELL / 2
        for axis, here in (1, self.x - self.left - half), (0, self.y - self.bottom - half):
            if abs(here) > 6:           # keep it in the middle
                n = int(round(here / self.CELL))
                self.walls = np.roll(self.walls, -n, axis=axis)
                gone = slice(-n, None) if n > 0 else slice(0, -n)
                self.walls[(slice(None), gone) if axis else gone] = 0
                if axis:
                    self.left += n * self.CELL
                else:
                    self.bottom += n * self.CELL
        w = self.turn(p, self.yaw)
        gx, gy = (w[0] + self.x - self.left) / self.CELL, (w[1] + self.y - self.bottom) / self.CELL
        ix = np.floor(gx).astype(int)[:, None] + self.around[0]
        iy = np.floor(gy).astype(int)[:, None] + self.around[1]
        away = ((ix + 0.5 - gx[:, None]) ** 2 + (iy + 0.5 - gy[:, None]) ** 2) * self.CELL ** 2
        ok = (ix >= 0) & (iy >= 0) & (ix < self.SIZE) & (iy < self.SIZE)
        self.walls *= 0.998
        np.maximum.at(self.walls, (iy[ok], ix[ok]), np.exp(-away[ok] / (2 * 0.06 ** 2)).astype(np.float32))


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        s = termios.tcgetattr(fd)
        s[0] = s[1] = s[3] = 0
        s[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        s[4] = s[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, s)
        termios.tcflush(fd, termios.TCIFLUSH)
    except Exception:
        os.close(fd)
        raise
    return fd


def lines(fd, silence=2.0):
    left = b""
    while True:
        if not select.select([fd], [], [], silence)[0]:
            raise OSError("it's connected but sends nothing. Is dume_imu.ino on the Arduino?")
        data = os.read(fd, 4096)
        if not data:
            raise OSError("it got unplugged")
        *done, left = (left + data).split(b"\n")
        left = left[-200:]
        yield from done


def load(name):
    try:
        v = [float(x) for x in json.load(open(SAVED))[name]]
        ok = len(v) == 3 and all(map(math.isfinite, v))
        if ok and name in ("level", "front"):       # these are directions, so they must be 1 long
            ok = 0.9 < math.hypot(*v) < 1.1
        return v if ok else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def find_offset(poses):
    """However it's turned, gravity is always 1 g. So the readings lie on a ball, and the middle
    of the ball is how far off the sensor is. Returns (offset, size of g it feels, worst error)."""
    p = np.array(poses)
    answer = np.linalg.lstsq(np.c_[2 * p, np.ones(len(p))], (p ** 2).sum(1), rcond=None)[0]
    offset = answer[:3]
    size = math.sqrt(max(0.0, answer[3] + offset @ offset))
    return offset, size, float(np.abs(np.linalg.norm(p - offset, axis=1) - size).max())


def save_level(port):
    """Learns how the IMU sits on the LiDAR, so it can be stuck on crooked or turned."""
    offset = np.array(load("accel_offset") or sys.exit("Run --calibrate first."))
    fd = open_port(port)
    stream = lines(fd)

    def hold(good, need):
        """Waits until it's still and good(up) is true. Returns which way is up."""
        last, waiting = collections.deque(maxlen=need), time.monotonic()
        for line in stream:
            if time.monotonic() - waiting > 60:
                sys.exit("I waited a minute and it wasn't right, so NOT SAVED. Try again.")
            got = parse(line)
            if not got:
                continue
            last.append(np.r_[got[1] - offset, got[2]])
            if len(last) < need:
                continue
            a = np.array(last)
            if a[:, :3].std(0).max() > 0.6 or a[:, 3:].std(0).max() > math.radians(2.5):
                continue
            gravity = a[:, :3].mean(0)
            if not 0.9 * G < np.linalg.norm(gravity) < 1.1 * G:
                sys.exit("The numbers look wrong, so NOT SAVED. Run --calibrate again.")
            if good(unit(gravity)):
                return unit(gravity)

    try:
        print("1. Put the LiDAR flat on the table and let go of it...", flush=True)
        level = hold(lambda up: True, 200)
        print("   Got it.\n2. Lift the end WITHOUT the motor, so the motor end points down "
              "about 20 degrees. Hold it there...", flush=True)
        down = hold(lambda up: 12 < math.degrees(math.acos(np.clip(up @ level, -1, 1))) < 45, 60)
    finally:
        os.close(fd)
    front = unit((down @ level) * level - down)     # the side that went down
    saved = json.load(open(SAVED))
    saved.update(level=[float(x) for x in level], front=[float(x) for x in front])
    with open(SAVED, "w") as f:
        json.dump(saved, f)
    print("   Got it.\nGOOD. Saved. Do this again only if the IMU moves on the LiDAR.")


def calibrate(port):
    print("Lay the IMU on each of its 6 sides, one at a time, like a dice.")
    print("Hold it still against something flat until it counts. The order doesn't matter.\n")
    poses, last = [], collections.deque(maxlen=100)
    fd = open_port(port)
    waiting = time.monotonic()
    try:
        for line in lines(fd):
            if time.monotonic() - waiting > 60:
                sys.exit(f"No new side for a minute, so I stopped at {len(poses)} of 6. NOT SAVED.\n"
                         "Try again. If you did all 6 and it still sticks, the sensor is broken.")
            if line.startswith(b"$E,"):
                sys.exit("Arduino: " + line[3:].decode(errors="replace").strip())
            got = parse(line)
            if not got:
                continue
            last.append(np.r_[got[1], got[2]])
            if len(last) < 100:
                continue
            a = np.array(last)
            now = a[:, :3].mean(0)
            still = a[:, :3].std(0).max() < 0.25 and a[:, 3:].std(0).max() < math.radians(0.6)
            if still and all(np.linalg.norm(now - p) > 0.9 * G for p in poses):
                poses.append(now)
                last.clear()
                waiting = time.monotonic()
                print(f"  {len(poses)} of 6 done." + ("  Now another side..." if len(poses) < 6 else ""), flush=True)
                if len(poses) == 6:
                    break
    finally:
        os.close(fd)
    offset, size, worst = find_offset(poses)
    reach = np.ptp(np.array(poses), axis=0) / G
    print("\nIt was off by (x, y, z):", " ".join(f"{x / G:+.2f}" for x in offset), "g")
    if reach.min() < 1.5 or not 0.9 * G < size < 1.1 * G or worst > 0.06 * G:
        print(f"Each direction should change by about 2 g. Yours: {' '.join(f'{x:.2f}' for x in reach)}. "
              f"Left over error: {worst / G:.2f} g")
        sys.exit("NOT SAVED. Try once more. If it says this again, the sensor is broken.")
    with open(SAVED, "w") as f:
        json.dump({"accel_offset": [float(x) for x in offset]}, f)
    print(f"Left over error: {worst / G:.3f} g\nGOOD. Saved, so you only do this once.")


def main():
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import Float32, String
    from tf2_ros import TransformBroadcaster

    class ImuNode(Node):
        def __init__(self):
            super().__init__("dume_imu")
            self.port = self.declare_parameter("port", "/dev/ttyACM0").value
            offset, level = load("accel_offset"), load("level")
            if level is None:
                self.get_logger().warning("No saved level, so it's however the LiDAR is right now.")
            if offset is None:
                self.get_logger().warning("This IMU hasn't been calibrated. It may still be fine.")
            self.attitude = Attitude(float(self.declare_parameter("imu_yaw_degrees", 0.0).value),
                                     offset or (0.0, 0.0, 0.0), level, load("front"))
            self.gate, self.position = Gate(), Position()
            self.history = collections.deque(maxlen=1500)       # (time, up, tilting, yaw)
            self.lock = threading.Lock()
            self.frozen_since = None
            self.without_imu = bool(self.declare_parameter("allow_without_imu", False).value)
            self.last_scan = self.last_now = -1e9
            self.restarts = 0
            self.counts = {"used": 0, "refused": 0}
            self.gaps = 0
            self.last_start, self.between = -1e9, collections.deque(maxlen=21)
            self.health_pub = self.create_publisher(String, "/localization_health", 10)
            self.create_timer(0.2, self.tell_health)
            self.said = None
            self.last_tilt = 0.0
            self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
            self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
            self.imu_pub = self.create_publisher(Imu, "/imu/data", 10)
            self.tilt_pub = self.create_publisher(Float32, "/lidar_tilt", 10)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(LaserScan, "/scan_raw", self.on_scan, qos_profile_sensor_data)
            self.create_timer(0.1, self.keep_position)
            threading.Thread(target=self.read, daemon=True).start()

        def seconds(self):
            return self.get_clock().now().nanoseconds / 1e9

        def say(self, text, bad=False):
            if text != self.said:           # only when something changes
                if bad:                     # ROS wants these on separate lines
                    self.get_logger().warning(text)
                else:
                    self.get_logger().info(text)
                self.said = text

        def read(self):
            while rclpy.ok():
                fd = None
                try:
                    fd = open_port(self.port)
                    for line in lines(fd):
                        if line.startswith(b"$E,"):
                            self.say("Arduino: " + line[3:].decode(errors="replace").strip(), bad=True)
                            continue
                        got = parse(line)
                        if got:
                            self.on_imu(*got)
                except Exception as problem:
                    if not rclpy.ok():
                        return
                    self.say(f"IMU problem on {self.port}: {problem}. "
                             "The map is frozen until it's back.", bad=True)
                    time.sleep(1)
                finally:
                    if fd is not None:
                        os.close(fd)

        def on_imu(self, us, acc, gyro):
            a = self.attitude
            if not a.ready:
                problem = a.calibrate(acc, gyro)
                if problem:
                    self.say(problem, bad=True)
                elif a.ready:
                    self.say("IMU ready.")
                return
            if a.check(acc, gyro):
                self.say(f"IMU problem: {a.fault}. The map is frozen.", bad=True)
                return                      # nothing goes in the history, so it counts as gone
            up, tilting, turning, acc, gyro = a.update(us, acc, gyro)
            now = self.get_clock().now()
            with self.lock:
                self.history.append((now.nanoseconds / 1e9 - IMU_DELAY, up, tilting, a.yaw))
            m = Imu()
            m.header.stamp, m.header.frame_id = now.to_msg(), "laser"
            m.orientation_covariance[0] = -1.0      # it doesn't know where north is
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, gyro)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, acc)
            for i in 0, 4, 8:
                m.angular_velocity_covariance[i] = 1e-5
                m.linear_acceleration_covariance[i] = 1e-2
            self.imu_pub.publish(m)

        def imu_works(self):
            with self.lock:
                return bool(self.history) and self.seconds() - self.history[-1][0] < IMU_LOST

        def clock_ok(self, now):
            """False once, when the clock jumped back. Then nothing from before counts anymore."""
            back, self.last_now = now < self.last_now - 0.5, now
            if back:
                with self.lock:
                    self.history.clear()
                me = self.position
                me.t, me.lost, me.quality, self.frozen_since = None, (now, 1.0), 0.0, None
                self.gate, self.restarts, self.last_scan = Gate(), self.restarts + 1, -1e9
                self.say("The clock jumped back, so I'm finding my place again.", bad=True)
            return not back

        def tell_health(self):
            now, me, a = self.seconds(), self.position, self.attitude
            self.clock_ok(now)
            with self.lock:
                imu_age = now - self.history[-1][0] if self.history else None
                tilt = math.degrees(math.acos(float(np.clip(self.history[-1][1][2], -1, 1)))) if self.history else None
            scan_age = now - self.last_scan if self.last_scan > 0 else None
            state, why = ("INIT", "the IMU isn't ready") if not a.ready else \
                ("FAULT", a.fault) if a.fault else \
                ("FAULT", "the IMU is gone") if imu_age is None or imu_age > IMU_LOST else \
                ("FROZEN", "it's tilted") if self.gate.frozen or a.settle else \
                ("INIT", "no scan yet") if scan_age is None or (me.saved is None) else \
                ("FAULT", "no scans are coming") if scan_age > 1.0 else \
                ("LOST", "the LiDAR sees nothing") if me.saw_nothing else \
                ("LOST", "I don't know where I am") if me.lost or me.quality < GOOD_FIT else \
                ("UNSURE", "the gyro and the LiDAR disagree") if abs(me.yaw_error) > math.radians(3) else \
                ("UNSURE", "it looks the same all along here") if me.unsure else ("OK", "")
            self.health_pub.publish(String(data=json.dumps({
                "v": 1, "time": round(now, 3), "ok": state == "OK", "state": state, "reason": why,
                "tilt": None if tilt is None else round(tilt, 1), "imu_age": None if imu_age is None else round(imu_age, 3),
                "scan_age": None if scan_age is None else round(scan_age, 3), "quality": round(me.quality, 2),
                "yaw_error": round(math.degrees(me.yaw_error), 2), "jumps": me.jumps, "restarts": self.restarts,
                **self.counts})))

        def yaw_now(self):
            with self.lock:
                return self.history[-1][3] if self.history else None

        def pass_on(self, m, ranges, turned):
            t = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
            frozen, self.frozen_since = (t - self.frozen_since if self.frozen_since else 0.0), None
            me, before = self.position, self.position.t
            if before is not None and t <= before:
                return
            old = (me.x, me.y, me.yaw)
            if turned is not None and self.attitude.gaps != self.gaps:
                self.gaps, me.yaw_unknown = self.attitude.gaps, me.saved is not None
            me.update(t, ranges, m.angle_min, m.angle_increment, turned, max(0.0, frozen))
            self.last_scan = t
            if turned is not None and me.quality > 0.6 and not me.lost and not me.unsure:
                self.attitude.correct_turning(0.02 * me.yaw_error)
            if me.lost:
                self.say("The LiDAR sees nothing. Is something covering it?" if me.saw_nothing else
                         "Finding where it is again. Hold it still, or take it back to where the map was.", bad=True)
            elif me.quality < 0.25:
                self.get_logger().warning("This scan doesn't fit the walls it knows. Move slower.",
                                          throttle_duration_sec=5.0)
            self.send(m.header.stamp, me.yaw)
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, "odom", "base_footprint"
            o.pose.pose.position.x, o.pose.pose.position.y = me.x, me.y
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(me.yaw / 2), math.cos(me.yaw / 2)
            if before is not None and not frozen:
                dx, dy, step = me.x - old[0], me.y - old[1], t - before
                c, s = math.cos(old[2]), math.sin(old[2])
                o.twist.twist.linear.x, o.twist.twist.linear.y = (c * dx + s * dy) / step, (c * dy - s * dx) / step
                o.twist.twist.angular.z = math.remainder(me.yaw - old[2], 2 * math.pi) / step
            off = 1.0 if me.lost else 0.25 if me.unsure else 0.0004 / max(me.quality, 0.1)
            o.pose.covariance[0] = o.pose.covariance[7] = off
            o.pose.covariance[35] = 0.5 if me.lost else 0.0005
            self.odom_pub.publish(o)
            if me.lost or me.quality < GOOD_FIT:    # not sure where it is yet, so don't draw it
                self.counts["refused"] += 1
                return
            self.counts["used"] += 1
            m.time_increment = 0.0          # it's already straightened. This stops others doing it twice
            m.intensities = []
            m.ranges = ranges
            self.scan_pub.publish(m)

        def on_scan(self, m):
            now = self.seconds()
            if not self.clock_ok(now):
                return
            if self.attitude.fault or not self.imu_works():
                self.counts["refused"] += 1
                if self.attitude.ready and self.without_imu:
                    self.gate.frozen = False
                    self.pass_on(m, [x if math.isfinite(x) else math.nan for x in m.ranges], None)
                elif self.attitude.ready:
                    self.frozen_since = self.frozen_since or m.header.stamp.sec + m.header.stamp.nanosec / 1e9
                return
            start, n = m.header.stamp.sec + m.header.stamp.nanosec / 1e9, len(m.ranges)
            if n < 10 or not 0 < now - start < 1.0:
                return
            with self.lock:                 # everything that happened during this scan
                during = [x for x in self.history if x[0] >= start - 0.05]
            if len(during) < 3:
                return
            times = np.array([x[0] for x in during])
            if times[0] > start or np.diff(times).max() > 0.08:
                return                      # part of it is missing, so skip this scan
            tilt = max(math.degrees(math.acos(float(np.clip(x[1][2], -1, 1)))) for x in during)
            speed = math.degrees(np.mean(sorted(x[2] for x in during)[-3:]))
            self.tilt_pub.publish(Float32(data=float(tilt)))
            if not self.gate.decide(tilt, speed, now) or self.attitude.settle:
                self.counts["refused"] += 1
                self.frozen_since = self.frozen_since or start
                self.say("Tilted, so the map is frozen until it's level again.", bad=True)
                return
            if not (self.position.lost or self.frozen_since):
                self.say("Level. Mapping.")
            # when each point was measured. The LiDAR spins the other way, so the last one came first
            length = m.scan_time if 0.02 < m.scan_time < 0.5 else 0.13
            # one turn can't take longer than the time between two scans, whatever the driver says
            if 0.02 < start - self.last_start < 0.5:
                self.between.append(start - self.last_start)
            self.last_start = start
            if len(self.between) >= 5:
                length = min(length, float(np.median(self.between)))
            when = start + length * np.arange(n - 1, -1, -1) / n
            ups = np.stack([np.interp(when, times, [x[1][k] for x in during]) for k in range(3)], axis=1)
            ups /= np.linalg.norm(ups, axis=1, keepdims=True)
            yaws = np.array([x[3] for x in during])
            first = float(np.interp(start, times, yaws))
            turns = np.interp(when, times, yaws) - first
            me = self.position
            c, s = math.cos(me.yaw), math.sin(me.yaw)
            vx, vy = me.speed_for_scan()
            ahead, side = c * vx + s * vy, c * vy - s * vx
            moved = (ahead * (when - start), side * (when - start))
            self.pass_on(m, straighten(m.ranges, m.angle_min, m.angle_increment, ups, turns, moved).tolist(), first)

        def keep_position(self):
            """While the map is frozen, keep saying where it is, so nothing thinks it's lost."""
            me, turned = self.position, self.yaw_now()
            if not self.gate.frozen or me.t is None or turned is None:
                return
            now = self.get_clock().now()
            if now.nanoseconds / 1e9 - me.t > 0.3:
                self.send(now.to_msg(), me.yaw + turned - me.last_turned)

        def send(self, stamp, yaw):
            m = TransformStamped()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, "odom", "base_footprint"
            m.transform.translation.x, m.transform.translation.y = self.position.x, self.position.y
            m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.tf.sendTransform(m)

    rclpy.init()
    node = ImuNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise


def self_test():
    """Checks the maths without a LiDAR or IMU."""
    rng = np.random.default_rng(1)

    def turn(axis, degrees):
        a, (x, y, z) = math.radians(degrees), unit(np.array(axis, float))
        k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        return np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k

    for mount in np.eye(3), turn([0, 0, 1], 0) @ turn([1, 0, 0], 180), turn([0, 1, 0], 12):
        a, us, bias = Attitude(), 0, np.radians([2, -1.5, 1])
        pose = np.eye(3)

        def go(axis, speed, seconds):
            nonlocal pose, us
            for _ in range(int(seconds * 100)):
                pose = pose @ turn(axis, speed * 0.01)
                us = (us + 10000) & 0xFFFFFFFF
                acc = mount.T @ pose.T @ [0, 0, G] + rng.normal(0, 0.05, 3)
                gyro = mount.T @ (np.radians(speed) * unit(np.array(axis, float))) + bias + rng.normal(0, 0.001, 3)
                if a.ready:
                    a.update(us, acc, gyro)
                else:
                    assert a.calibrate(acc, gyro) is None
        go([0, 0, 1], 0, 3.5)
        go([0, 0, 1], 45, 2)
        assert abs(math.degrees(a.yaw) - 90) < 1.5, math.degrees(a.yaw)
        go([1, 0, 0], 20, 1)
        assert np.degrees(np.arccos(np.clip(a.up @ pose.T[:, 2], -1, 1))) < 1, "tilt"
        assert abs(math.degrees(math.acos(a.up[2])) - 20) < 1
        go([1, 0, 0], -20, 1)
        assert math.degrees(math.acos(min(1, a.up[2]))) < 1

    # stuck on crooked and turned: it still knows which way it tilts
    mount = turn([2, -1, 0], 35) @ turn([0, 0, 1], 130)
    a, pose = Attitude(level=mount.T @ [0, 0, 1], front=mount.T @ [1, 0, 0]), turn([0, 1, 0], 10)
    for _ in range(300):
        a.calibrate(mount.T @ pose.T @ [0, 0, G], np.zeros(3))
    assert np.abs(a.up - pose.T @ [0, 0, 1]).max() < 1e-6
    # with a saved level, it can start tilted and still know
    a, pose = Attitude(level=[0, 0, 1]), turn([1, 0, 0], 15)
    for _ in range(300):
        a.calibrate(pose.T @ [0, 0, G], np.zeros(3))
    assert a.ready and abs(math.degrees(math.acos(a.up[2])) - 15) < 0.1

    n, step = 720, 2 * math.pi / 720
    angle = -math.pi + step * np.arange(n)
    real = np.minimum(2 / np.maximum(np.abs(np.cos(angle)), 1e-9), 1.5 / np.maximum(np.abs(np.sin(angle)), 1e-9))
    for degrees, axis, spin in (0, [1, 0, 0], 20), (3, [1, 0, 0], 0), (7, [1, 2, 0], -25):
        turns = np.radians(spin) * np.linspace(1, 0, n)         # it turned this much during the scan
        poses = [turn([0, 0, 1], math.degrees(t)) @ turn(axis, degrees) for t in turns]
        rays = np.array([p @ [math.cos(a), math.sin(a), 0] for p, a in zip(poses, angle)]).T
        with np.errstate(divide="ignore"):
            wall = np.minimum(2 / np.abs(rays[0]), 1.5 / np.abs(rays[1]))       # a 4 x 3 m room
            floor = np.where(rays[2] < 0, 0.4 / -rays[2], np.inf)
        out = straighten(np.minimum(wall, floor), -math.pi, step, [p.T[:, 2] for p in poses], turns)
        seen = np.isfinite(out)
        assert seen.sum() > n // 3 and not np.isinf(out).any()
        assert np.abs(out - real)[seen].max() < 0.05, (degrees, spin, np.abs(out - real)[seen].max())

    # walk and turn through that room, stop seeing for a while, and still know where it is
    me, noise = Position(), np.random.default_rng(2)
    for i in range(160):
        x, y, yaw = 0.8 * math.sin(i * 0.05), 0.5 * math.sin(i * 0.08), 0.9 * math.sin(i * 0.06)
        if 90 <= i < 98:
            continue
        a = angle + yaw
        with np.errstate(divide="ignore"):
            d = np.minimum(np.where(np.cos(a) > 0, 2 - x, 2 + x) / np.abs(np.cos(a)),
                           np.where(np.sin(a) > 0, 1.5 - y, 1.5 + y) / np.abs(np.sin(a)))
        me.update(i * 0.13, d + noise.normal(0, 0.01, n), -math.pi, step, yaw + 3e-5 * i, 1.0 if i == 98 else 0.0)
        assert math.hypot(me.x - x, me.y - y) < 0.06, (i, me.x - x, me.y - y)
        assert abs(math.degrees(me.yaw - yaw)) < 1.5, i

    # when something's wrong it has to say so, instead of looking fine
    def seen(x, y, yaw, w=2.0, h=1.5):
        a = angle + yaw
        with np.errstate(divide="ignore"):
            d = np.minimum(np.where(np.cos(a) > 0, w - x, w + x) / np.abs(np.cos(a)),
                           np.where(np.sin(a) > 0, h - y, h + y) / np.abs(np.sin(a)))
        return np.where(d < 8, d + noise.normal(0, 0.01, n), np.nan)
    t = me.t
    assert not me.lost and not me.unsure
    for i in range(5):                      # covered
        t += 0.13
        me.update(t, np.full(n, np.nan), -math.pi, step, yaw, 0.0)
    assert me.lost and me.quality == 0 and me.saw_nothing
    t += 0.13
    me.update(t, seen(x, y, yaw), -math.pi, step, yaw, 0.0)
    assert not me.lost and math.hypot(me.x - x, me.y - y) < 0.06
    me.t, me.lost, me.quality = None, (1.0, 1.0), 0.0       # the clock jumped back
    me.update(1.13, seen(x, y, yaw), -math.pi, step, yaw, 0.0)
    assert not me.lost and math.hypot(me.x - x, me.y - y) < 0.06
    for i in range(100):                    # somewhere completely different
        me.update(1.3 + i * 0.13, seen(3, -2, yaw, 5, 4), -math.pi, step, yaw, 0.0)
        assert i < 12 or me.lost and me.quality == 0, i
    hall = Position()
    for i in range(20):                     # a long hallway: it can't tell how far along it is
        hall.update(i * 0.13, seen(0, 0, 0, 50, 1), -math.pi, step, 0.0, 0.0)
    assert hall.unsure

    # standing still with a gyro that drifts a little: it has to notice, or the map slowly turns
    for drift in (0.05, 0.2, 0.5):
        slow = Position()
        for i in range(300):
            slow.update(i * 0.13, seen(0.3, 0.2, 0.4), -math.pi, step, 0.4 + math.radians(drift) * 0.13 * i, 0.0)
        assert abs(math.degrees(slow.yaw - 0.4)) < 1.0, (drift, math.degrees(slow.yaw))

    # standing still, but it thinks a scan takes longer than it does. The scan may not start to flip
    for wrong in 1.0, 1.5, 2.0:
        still, level, spots = Position(), np.tile([0, 0, 1.0], (n, 1)), []
        for i in range(120):
            when = 0.13 * wrong * np.arange(n - 1, -1, -1) / n
            vx, vy = still.speed_for_scan()
            r = straighten(seen(0.3, 0.2, 0), -math.pi, step, level, np.zeros(n), (vx * when, vy * when))
            still.update(i * 0.13, r, -math.pi, step, 0.0, 0.0)
            spots.append((still.x, still.y))
        assert np.ptp(spots[40:], axis=0).max() < 0.03, wrong

    # the gyro was gone while someone turned it
    def odd(x, y, yaw):                     # a room with a cupboard, so every way looks different
        d = seen(x, y, yaw)
        a = np.remainder(angle + yaw, 2 * math.pi)
        for low, high, far in (0.3, 0.8, 1.1), (1.9, 2.5, 0.9), (3.5, 3.7, 0.8):
            d = np.where((a > low) & (a < high), np.minimum(d, far), d)
        return d
    for turned_by, room_, knows in (180, odd, True), (90, odd, True), (40, odd, True), (180, seen, False):
        gone = Position()
        for i in range(30):
            gone.update(i * 0.13, room_(0, 0, 0), -math.pi, step, 0.0, 0.0)
        gone.yaw_unknown = True
        for i in range(10):
            gone.update(6 + i * 0.13, room_(0, 0, math.radians(turned_by)), -math.pi, step, 0.0, 2.0 if i == 0 else 0.0)
        if knows:
            assert not gone.lost and abs(math.degrees(math.remainder(gone.yaw - math.radians(turned_by), 2 * math.pi))) < 2, turned_by
        else:
            assert gone.lost and gone.quality == 0

    out = straighten(np.where(angle > 0, np.inf, 1.0), -math.pi, step, np.tile([0, 0, 1.0], (n, 1)), np.zeros(n))
    assert np.isnan(out[n // 2 + 2:-2]).all() and np.isfinite(out[2:n // 2 - 2]).all()     # nothing back = don't know
    good_acc, still = np.array([0, 0, G]), np.radians([0.1, 0.2, -0.1])
    for wrong in "same", "same gyro", "no gravity", "too fast":
        a = Attitude()
        for i in range(80):
            wobble = noise.normal(0, 0.01, 3)
            a.check(good_acc + wobble, still + wobble * 0.01)
        assert a.fault is None
        for i in range(70):
            wobble = noise.normal(0, 0.01, 3)
            a.check(*{"same": (good_acc, still), "same gyro": (good_acc + wobble, still),
                      "no gravity": (wobble, still + wobble), "too fast": (good_acc + wobble, still + 99)}[wrong])
        assert a.fault, wrong
        for i in range(60):
            wobble = noise.normal(0, 0.01, 3)
            a.check(good_acc + wobble, still + wobble * 0.01)
        assert a.fault is None, "it has to recover"
    # 5 seconds of driving off can't look like tilting
    a = Attitude(level=[0, 0, 1])
    for i in range(300):
        a.calibrate(good_acc, np.zeros(3))
    for i in range(500):
        a.update(i * 10000, np.array([0.7, 0, G]), np.zeros(3))
    assert math.degrees(math.acos(a.up[2])) < FREEZE

    g = Gate()
    assert not Gate().decide(math.nan, 0, 0)
    assert [g.decide(*x) for x in ((0, 0, 0), (2, 5, .1), (10, 5, .2), (0, 0, .3), (0, 0, .7), (0, 90, .8))] \
        == [True, True, False, False, True, False]
    off = np.array([0.3, -0.2, 6.5])        # a sensor that's really far off
    sides = [turn([1, 2, 3], 4) @ v * G + off for v in np.vstack([np.eye(3), -np.eye(3)])]
    found, size, worst = find_offset(sides)
    assert np.abs(found - off).max() < 1e-6 and abs(size - G) < 1e-6 and worst < 1e-6

    good = b"I,123,1,-2,8192,4,5,6"
    check = 0
    for byte in good:
        check ^= byte
    assert parse(b"$" + good + b"*%02X\r" % check)[0] == 123 and parse(b"$" + good + b"*00") is None
    huge = b"I,123,1,-2,99999,4,5,6"
    assert parse(b"$" + huge + b"*%02X" % functools.reduce(lambda a, b: a ^ b, huge)) is None
    print("All the maths checks passed.")


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        self_test()
    elif "--calibrate" in sys.argv or "--level" in sys.argv:
        job = "--level" if "--level" in sys.argv else "--calibrate"
        where = sys.argv[sys.argv.index(job) + 1:]
        try:
            (save_level if job == "--level" else calibrate)(where[0] if where else "/dev/ttyACM0")
        except KeyboardInterrupt:
            print("\nStopped. Nothing was saved.")
        except OSError as problem:
            sys.exit(f"IMU problem: {problem}")
    else:
        main()
