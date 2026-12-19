"""Render the full lab sweep and an actual bounded Gazebo mission."""

import json
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from art import AMBER, BG, BLUE, MINT, MUTED, WHITE, Canvas, S, save
from PIL import Image, ImageColor

from ranger_coverage.planner import Grid, plan
from ranger_sim.model import World

FOLDER = Path("build/demos/gazebo/coverage")


def lab():
    world = World(Path(get_package_share_directory("ranger_gazebo")) / "config/lab.yaml")
    config = Path(get_package_share_directory("ranger_bringup")) / "config/coverage.yaml"
    settings = yaml.safe_load(config.read_text())["coverage_planner"]["ros__parameters"]
    grid = Grid(
        float(np.float32(world.resolution)),
        (world.x, world.y, 0.0),
        settings["spacing"],
        settings["clearance"],
        settings["free_threshold"],
    )
    route = plan(
        world.blocked.astype(np.int8) * 100, grid, (settings["start_x"], settings["start_y"])
    )
    print(f"Lab: {route.visited} samples, {route.revisits} revisits, {route.length:.2f} m")
    # Coordinates of the 12 x 8 m room in the masthead.
    scale = 50
    room = np.where(
        world.blocked[::-1, :, None], ImageColor.getrgb("#7793AE"), ImageColor.getrgb("#172B40")
    )
    background = Image.fromarray(room.astype(np.uint8)).resize(
        (600 * S, 400 * S), Image.Resampling.NEAREST
    )
    points = [(828 + x * scale, 228 - y * scale) for x, y, _ in route.poses]
    nodes = list(dict.fromkeys(points))
    frames = []
    seen = set()
    for i, (x, y) in enumerate(points):
        seen.add((x, y))
        c = Canvas(1152, 456)
        c.image.paste(background, (528 * S, 28 * S))
        for px, py in nodes:
            if (px, py) in seen:
                c.box(px - 15, py - 15, 30, 30, "#174845", 4)
            else:
                c.dot(px, py, 2.8, "#506880")
        c.line(points, "#385572", 1.5)
        c.line(points[: i + 1], MINT, 3)
        for px, py in seen:
            c.dot(px, py, 3.3, MINT)
        for j in range(1, i + 1):
            if points[j] in points[:j]:
                c.line(points[j - 1 : j + 1], AMBER, 3)
        c.dot(x, y, 10, BG, WHITE, 2)
        c.dot(x, y, 4.5, WHITE)
        c.text(42, 49, "ROS 2   /   RANGER MINI", 18, MINT)
        c.text(38, 121, "Coverage", 58, WHITE, "bold")
        c.text(38, 184, "Path Planning", 54, WHITE, "bold")
        c.text(43, 253, "Reachable samples", 19, MUTED)
        c.text(479, 253, f"{len(seen)} / {len(nodes)}", 21, WHITE, anchor="rm")
        c.box(43, 277, 436, 5, "#233850")
        c.box(43, 277, 436 * len(seen) / len(nodes), 5, MINT)
        c.text(43, 318, "Planned distance", 18, MUTED)
        c.text(479, 318, f"{route.length:.2f} m", 20, WHITE, anchor="rm")
        c.text(43, 355, "Sample spacing", 18, MUTED)
        c.text(479, 355, f"{grid.spacing:.2f} m", 20, WHITE, anchor="rm")
        for x0, label, color in [(49, "First visit", MINT), (267, "Revisit", AMBER)]:
            c.dot(x0, 409, 5, color)
            c.text(x0 + 17, 409, label, 18, WHITE, "regular")
        frames.append(c.finish())
    save("coverage-lab", frames, 60, 1500)


def mission():
    recording = json.loads((FOLDER / "run.json").read_text())
    route = recording["route"]
    samples = recording["samples"]
    if samples[-1][-1] != len(route):
        raise ValueError("Incomplete coverage recording")
    # Space samples by motion and waypoint transitions to shorten Nav2 waits.
    xy = np.array(samples)[:, 1:3]
    distances = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    print(f"Gazebo: {samples[-1][0]:.1f} sim seconds, {distances.sum():.2f} m including approach")
    progress = np.r_[0, distances + 0.08 * np.diff(np.array(samples)[:, 3])].cumsum()
    indices = np.searchsorted(progress, np.linspace(0, progress[-1], 125))
    indices[-1] = len(samples) - 1

    def project(x, y):
        return 857 + (x - 0.60) * 175, 259 - (y - 0.325) * 175

    planned = [project(*p) for p in route]
    trace = [project(*p) for p in xy]
    frames = []
    for i in indices:
        num = samples[i][-1]
        c = Canvas(1104, 544)
        c.text(23, 32, "GAZEBO   /   COVERAGE", 18, MINT)
        c.text(627, 32, "Nav2 waypoints", 18, MUTED)
        c.text(1080, 32, f"{num:02d} / {len(route):02d}", 24, WHITE, "bold", anchor="rm")
        with Image.open(FOLDER / f"{i}.png") as photo:
            c.image.paste(photo.resize((576 * S, 432 * S)), (20 * S, 60 * S))
        c.box(622, 60, 462, 432, "#13263A", 9)
        for x in range(647, 1080, 26):
            for y in range(80, 470, 26):
                c.dot(x, y, 1, "#2B4059")
        c.line(planned, BLUE, 3)
        for j, (px, py) in enumerate(planned):
            color = MINT if j < num else AMBER if j == num else BLUE
            c.dot(px, py, 7, BG, color, 2)
            # Keep the labels clear of row transitions and tracking error.
            label_y = py + 26 if py > 300 or j == 7 else py - 26
            c.text(px, label_y, str(j + 1), 15, color, anchor="mm")
        c.line(trace[: i + 1], MINT, 3)
        c.dot(*trace[i], 7, WHITE, BG, 2)
        c.text(
            852,
            449,
            "Mission complete" if num == len(route) else f"Target  {num + 1:02d}",
            19,
            WHITE,
            anchor="mm",
        )
        c.text(22, 518, "Ranger Mini   /   overhead camera", 16, MUTED)
        for x, text, color in [
            (642, "Plan", BLUE),
            (758, "Odometry", MINT),
            (933, "Target", AMBER),
        ]:
            c.dot(x, 518, 5, color)
            c.text(x + 16, 518, text, 17, WHITE, "regular")
        frames.append(c.finish())
    save("gazebo-coverage", frames, 85, 1400)


if __name__ == "__main__":
    lab()
    mission()
