"""Draw spatial replays from ROS topics and the actual coverage planner."""

import gzip
import json
import math
from pathlib import Path

import numpy as np
from art import AMBER, BG, BLUE, MINT, MUTED, Canvas, S, save
from PIL import Image, ImageColor

from ranger_coverage.planner import Grid, plan


def load(name):
    with gzip.open(Path("build/demos") / name / "data.json.gz", "rt") as f:
        return json.load(f)


class View:
    def __init__(self, maps, mission=False):
        self.maps = maps
        self.layers = {}
        self.width = 74 if mission else 42
        self.cx, self.cy = (0.925, 0.175) if mission else (4.5, 2)

    def xy(self, point):
        return 320 + (point[0] - self.cx) * self.width, 207 - (point[1] - self.cy) * self.width

    def background(self, index):
        item = self.maps[index]
        image = Canvas()
        cells = np.array(item["data"]).reshape(-1, item["w"])[::-1]
        h, w = cells.shape
        color = np.full((h, w, 3), ImageColor.getrgb(BG), np.uint8)
        color[cells == 0] = ImageColor.getrgb("#1A3047")
        color[cells > 0] = ImageColor.getrgb("#93B2CC")
        x, y = self.xy(item["origin"])
        res = item["res"] * self.width * S
        tile = Image.fromarray(color).resize(
            (round(w * res), round(h * res)), Image.Resampling.NEAREST
        )
        image.image.paste(tile, (round(x * S), round(y * S) - tile.height))
        for x in np.arange(320 % self.width, 630, self.width):
            for y in np.arange(207 % self.width, 354, self.width):
                if y > 55:
                    image.dot(x, y, 0.85, "#395774")
        return image.image

    def canvas(self, index=0):
        c = Canvas()
        if index not in self.layers:
            self.layers[index] = self.background(index)
        c.image.paste(self.layers[index])
        return c


def spatial_frames(frames, count):
    # Uniform distance sampling keeps slow turns visible and shortens stationary waits.
    poses = np.array([f["pose"] for f in frames])
    poses[:, 2] = np.unwrap(poses[:, 2]) * 0.18
    dist = np.r_[0, np.linalg.norm(np.diff(poses, axis=0), axis=1)].cumsum()
    return np.searchsorted(dist, np.linspace(0, dist[-1], count))


def replay(name):
    data = load(name)
    frames = data["frames"]
    if name == "localization":
        frames = [f for f in frames if f["particles"]]
    view = View(data["maps"], name == "mission")
    track = [view.xy(f["pose"]) for f in frames]
    output = []
    indices = spatial_frames(frames, 82)
    indices[-1] = len(frames) - 1
    for step, i in enumerate(indices):
        frame = frames[i]
        x, y = track[i]
        yaw = frame["pose"][2]
        c = view.canvas(frame["grid"])
        if name == "slam":
            c.header(
                "03", "SLAM Toolbox", f"MAP  {frame['grid'] + 1:02d} / {len(data['maps']):02d}"
            )
            for k, r in enumerate(frame["scan"]):
                if r is None:
                    continue
                a = math.radians(k - 180) + yaw
                end = (x + math.cos(a) * r * view.width, y - math.sin(a) * r * view.width)
                if k % 8 == 0:
                    c.line([(x, y), end], "#28717A", 1.2)
                c.dot(*end, 1.75, MINT)
            c.line(track[: i + 1], AMBER, 3)
            legend = (MINT, "Laser returns"), (AMBER, "Robot trajectory")
        elif name == "localization":
            particles = frame["particles"]
            c.header("04", "AMCL", f"{len(particles):,} PARTICLES")
            c.line(track[: i + 1], MINT, 3)
            for pt in particles:
                c.dot(*view.xy(pt), 0.9, AMBER)
            legend = (AMBER, "Pose hypotheses"), (MINT, "Estimated trajectory")
        elif name == "navigation":
            goal = view.xy(data["goal"])
            remaining = math.dist(frame["pose"][:2], data["goal"])
            c.header(
                "05",
                "Nav2 navigation",
                f"{remaining:4.1f} m TO GOAL" if i < len(frames) - 1 else "GOAL REACHED",
            )
            path = [view.xy(p) for p in frame["plan"]]
            c.line(path, AMBER, 3)
            c.line(track[: i + 1], MINT, 4)
            c.dot(*goal, 12, BG, AMBER, 2)
            c.dot(*goal, 5, AMBER)
            legend = (AMBER, "Nav2 plan"), (MINT, "Estimated trajectory")
        else:
            completed = frame["completed"]
            route = [view.xy(p) for p in data["route"]]
            c.header("08", "FollowWaypoints", f"{completed:02d} / {len(route):02d} DONE")
            c.line(route, "#678EAF", 2)
            c.line(track[: i + 1], MINT, 4)
            for j, (u, v) in enumerate(route):
                color = MINT if j < completed else AMBER if j == completed else MUTED
                c.dot(u, v, 14, BG, color, 2)
                c.text(u, v, str(j + 1), 15, color, anchor="mm")
            legend = (AMBER, "Active waypoint"), (MINT, "Completed waypoints")
        if name != "mission" or frame["completed"] < len(data["route"]):
            c.robot(x, y, yaw)
        c.footer(*legend, step / (len(indices) - 1))
        output.append(c.finish())
    save(name, output, 90)


def previews():
    data = load("navigation")
    view = View(data["maps"])
    route = data["route"]
    cells = len(set(map(tuple, route)))
    waypoints = list(map(view.xy, route))
    frames = []
    for i, p in enumerate(waypoints):
        c = view.canvas()
        visited = set(waypoints[: i + 1])
        c.header("06", "Coverage plan", f"{len(visited):02d} / {cells} CELLS")
        for cell in set(waypoints) - visited:
            c.dot(*cell, 2.7, "#6584A2")
        for a, b in zip(waypoints[:i], waypoints[1 : i + 1], strict=True):
            c.line([a, b], MINT, 3)
        for cell in visited:
            c.dot(*cell, 3.5, MINT)
        target = waypoints[min(i + 1, len(waypoints) - 1)]
        c.robot(*p, math.atan2(p[1] - target[1], target[0] - p[0]))
        c.footer((MINT, "Planned sweep"), (MUTED, "Unvisited samples"), i / (len(route) - 1))
        frames.append(c.finish())
    save("coverage", frames, 60)

    # Show one complete detour. Use the default sweep as a reference for resumption.
    item = data["maps"][0]
    grid = Grid(item["res"], (*item["origin"], 0.0))
    matrix = np.asarray(item["data"]).reshape(-1, item["w"])
    charged = plan(matrix, grid, stations=(route[0],), battery_steps=100)
    path = [view.xy(p) for p in charged.poses]
    dock = path.index(path[0], 1)
    pause = next(i - 1 for i, p in enumerate(path) if p != waypoints[i])
    resume = dock + (dock - pause)
    assert charged.recharges == 1 and path[pause] == path[resume]
    frames = []
    times = [*range(pause - 10, dock), *[dock] * 8, *range(dock + 1, resume + 11)]
    for step, i in enumerate(times):
        c = view.canvas()
        level = 100 - i if i < dock else 100 - (i - dock)
        c.header("07", "Dock & resume", f"{level:03d} / 100 STEPS")
        c.line(waypoints[: pause + 1], "#3B647B", 2)
        c.line(path[pause : dock + 1], "#536279", 2)
        c.line(path[pause - 10 : min(pause, i) + 1], MINT, 3)
        if i > pause:
            c.line(path[pause : min(i, dock) + 1], AMBER, 4)
        if i > dock:
            c.line(path[dock : i + 1], MINT, 4)
        c.dot(*path[pause], 8, BG, BLUE, 3)
        x, y = path[0]
        c.box(x - 13, y - 13, 26, 26, AMBER, 5)
        c.poly(
            [
                (x + 2, y - 10),
                (x - 7, y + 1),
                (x, y + 1),
                (x - 2, y + 10),
                (x + 7, y - 2),
                (x + 1, y - 2),
            ],
            BG,
        )
        if i != dock:
            c.robot(*path[i], charged.poses[i][2])
        else:
            c.dot(x, y, 20, None, MINT, 2)
        c.footer((AMBER, "Return to dock"), (MINT, "Resume sweep"), step / (len(times) - 1))
        frames.append(c.finish())
    save("charging", frames, 110)


if __name__ == "__main__":
    previews()
    for demo in ("slam", "localization", "navigation", "mission"):
        replay(demo)
