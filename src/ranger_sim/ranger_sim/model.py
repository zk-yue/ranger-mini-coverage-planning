"""Ideal no-slip wheel kinematics and a PGM-based planar laser world."""

import math
from pathlib import Path

import numpy as np
import yaml

# FL, FR, RL, RR. base_link is centered between the four steering axes.
WHEELS = ("front_left", "front_right", "rear_left", "rear_right")
WHEEL_RADIUS = 0.1
WHEELBASE = 0.36
TRACK = 0.34317
BODY_RADIUS = 0.38
BEAMS = 360
MAX_RANGE = 20.0


def wheel_commands(vx, vy, omega, *, wheelbase=WHEELBASE, track=TRACK, radius=WHEEL_RADIUS):
    """Return (steer angle, angular speed) pairs with reversible drives."""
    for x in (wheelbase / 2, -wheelbase / 2):
        for y in (track / 2, -track / 2):
            dx, dy = vx - omega * y, vy + omega * x
            angle = math.atan2(dy, dx)
            speed = math.hypot(dx, dy) / radius
            if abs(angle) > math.pi / 2:
                angle -= math.copysign(math.pi, angle)
                speed = -speed
            yield angle, speed


def integrate(pose, velocity, dt):
    x, y, yaw = pose
    vx, vy, omega = velocity
    mid = yaw + omega * dt / 2
    c, s = math.cos(mid), math.sin(mid)
    return x + (vx * c - vy * s) * dt, y + (vx * s + vy * c) * dt, yaw + omega * dt


class World:
    def __init__(self, map_yaml):
        path = Path(map_yaml)
        config = yaml.safe_load(path.read_text())
        self.resolution = float(config["resolution"])
        self.x, self.y, yaw = config["origin"]
        if yaw or self.resolution <= 0 or config.get("mode", "trinary") != "trinary":
            raise ValueError("Simulation requires a trinary map with zero origin yaw")
        with (path.parent / config["image"]).open("rb") as image:
            if image.readline().strip() != b"P5":
                raise ValueError("Simulation requires binary PGM (P5)")
            line = image.readline()
            while line.startswith(b"#"):
                line = image.readline()
            self.width, self.height = map(int, line.split())
            if int(image.readline()) != 255:
                raise ValueError("Simulation requires 8-bit pixels")
            pixels = np.frombuffer(image.read(), dtype=np.uint8)
        # PGM has a top-left origin, the grid has a bottom-left origin.
        gray = pixels.reshape(self.height, self.width)[::-1] / 255.0
        occupancy = gray if config["negate"] else 1.0 - gray
        self.blocked = occupancy >= config["free_thresh"]
        self.angles = np.linspace(-math.pi, math.pi, BEAMS, endpoint=False)
        self.ranges = np.arange(self.resolution, MAX_RANGE, self.resolution / 2)

    def clear(self, x, y):
        col = math.floor((x - self.x) / self.resolution)
        row = math.floor((y - self.y) / self.resolution)
        n = math.ceil(BODY_RADIUS / self.resolution)
        if not n <= col < self.width - n or not n <= row < self.height - n:
            return False
        return not self.blocked[row - n : row + n + 1, col - n : col + n + 1].any()

    def scan(self, x, y, yaw):
        angles = self.angles[:, None] + yaw
        cols = np.floor((x - self.x + np.cos(angles) * self.ranges) / self.resolution)
        rows = np.floor((y - self.y + np.sin(angles) * self.ranges) / self.resolution)
        hits = self.blocked[
            rows.astype(int).clip(0, self.height - 1), cols.astype(int).clip(0, self.width - 1)
        ]
        hits |= (rows < 0) | (rows >= self.height) | (cols < 0) | (cols >= self.width)
        return np.where(hits.any(axis=1), self.ranges[hits.argmax(axis=1)], np.inf)
