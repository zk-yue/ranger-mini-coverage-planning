"""Render coverage comparisons from installed maps, incremental search and archived poses."""

import math
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_share_directory
from art import AMBER, BG, BLUE, MINT, MUTED, PANEL, WHITE, Canvas, S, save
from PIL import Image, ImageColor

from ranger_coverage.dstar import DStarLite
from ranger_coverage.history import experiment
from ranger_coverage.planner import Grid, plan
from ranger_sim.model import World

WALL = "#839EB5"
FLOOR = "#182E45"
RED = "#FF716F"


def floorplan(blocked, size):
    colors = [ImageColor.getrgb(c) for c in (FLOOR, WALL)]
    pixels = np.array(colors, np.uint8)[blocked[::-1].astype(int)]
    return Image.fromarray(pixels).resize(
        tuple(round(n * S) for n in size), Image.Resampling.NEAREST
    )


def load_map(file):
    world = World(Path(get_package_share_directory("ranger_gazebo")) / file)
    grid = Grid(float(np.float32(world.resolution)), (world.x, world.y, 0.0))
    return world, grid, world.blocked.astype(np.int8) * 100


def cursor(c, point, color=MINT):
    c.dot(*point, 9, BG, color, 2)
    c.dot(*point, 4, WHITE)


def compare():
    world, grid, data = load_map("config/lab.yaml")
    axes = ("horizontal", "vertical")
    routes = [plan(data, grid, axis=axis, search="dstar8") for axis in axes]
    best = plan(data, grid, axis="auto", search="dstar8")
    if best != min(routes, key=lambda r: len(r.poses)) or routes[0].visited != routes[1].visited:
        raise RuntimeError("Sweep selection or reachable component changed")
    background = floorplan(world.blocked, (510, 340))
    frames = []
    for frame in range(max(len(r.poses) for r in routes)):
        c = Canvas(1104, 486)
        for j, (axis, route) in enumerate(zip(axes, routes, strict=True)):
            x = 28 + j * 538
            color = MINT if route == best else BLUE
            pts = [(x + 255 + u * 42.5, 238 - v * 42.5) for u, v, _ in route.poses]
            c.text(x, 34, axis.capitalize(), 24, WHITE, "bold")
            if route == best:
                c.box(x + 133, 20, 80, 27, "#12463F", 7)
                c.text(x + 173, 34, "AUTO", 16, MINT, anchor="mm")
            c.text(
                x + 510, 34, f"{len(pts)} poses  ·  {route.length:.1f} m", 18, color, anchor="rm"
            )
            c.image.paste(background, (x * S, 68 * S))
            last = min(frame, len(pts) - 1)
            seen = set(pts[: last + 1])
            for px, py in set(pts):
                if (px, py) in seen:
                    c.box(px - 12, py - 12, 24, 24, "#164847" if j else "#223F63", 3)
                else:
                    c.dot(px, py, 2.2, "#53718C")
            c.line(pts[: last + 1], color, 3)
            for i, leg in enumerate(route.legs[:last]):
                if leg == "connector":
                    c.line(pts[i : i + 2], AMBER, 3)
            cursor(c, pts[last], color)
            c.box(x, 426, 510, 4, "#253D56")
            c.box(x, 426, 510 * len(seen) / route.visited, 4, color)
            c.text(x, 456, f"{len(seen):3} / {route.visited} samples", 18, WHITE)
            c.text(x + 510, 456, f"{last + 1 - len(seen):2} revisits", 18, AMBER, anchor="rm")
        frames.append(c.finish())
    save("sweep-axis", frames, 60, 1800)


def repair():
    # A single closed gate changes which dock is cheapest on this synthetic grid.
    data = np.zeros((11, 21), dtype=np.int8)
    data[3:8, 10] = 100
    data[5, 10] = 0
    for y in (1, 7):
        for x in (4, 13):
            data[y : y + 3, x : x + 3] = 100
    grid = Grid(1, (0, 0, 0), 1, 0)
    docks = [(18, 5), (17, 9)]
    search = DStarLite(grid.graph(data, diagonal=True), docks, diagonal=True)
    first = search.path((1, 5))
    stop = first.index((7, 5))
    closed = data.copy()
    closed[5, 10] = 100
    graph = grid.graph(closed, diagonal=True)
    search.update(graph, docks)
    second = search.path(first[stop])
    if (
        first[-1] != docks[0]
        or second[-1] != docks[1]
        or any(b not in graph[a] for a, b in zip(second, second[1:], strict=False))
    ):
        raise RuntimeError("Expected a safe route to the second dock")

    def xy(cell):
        return 320 + (cell[0] - 10) * 27, 207 - (cell[1] - 5) * 27

    frames = []
    for i in range(100):
        changed = i >= 32
        repaired = i >= 44
        route = second if repaired else first
        progress = min((i - 44) / 5, len(second) - 1) if repaired else min(i / 5, stop)
        current = math.floor(progress)
        x, y = xy(route[current])
        nx, ny = xy(route[min(current + 1, len(route) - 1)])
        dot = (x + (nx - x) * (progress - current), y + (ny - y) * (progress - current))
        c = Canvas()
        label = "DOCK B" if repaired else "GATE CLOSED" if changed else "DOCK A"
        c.header("09", "D* Lite", label)
        c.box(26, 53, 588, 307, PANEL, 10)
        for row, col in np.ndindex(data.shape):
            px, py = xy((col, row))
            if data[row, col]:
                c.box(px - 12, py - 12, 24, 24, WALL, 4)
            else:
                c.dot(px, py, 1.6, "#405978")
        if changed:
            c.line([xy(p) for p in first[stop:]], "#834556", 2)
        if not changed or repaired:
            c.line([dot, *(xy(p) for p in route[current + 1 :])], AMBER, 3)
            for cell in route[current + 1 :]:
                c.dot(*xy(cell), 3.2, AMBER)
        if changed:
            c.box(308, 195, 24, 24, RED, 4)
            c.line([(314, 201), (326, 213)], BG, 3)
            c.line([(314, 213), (326, 201)], BG, 3)
        for dock, letter in zip(docks, "AB", strict=True):
            px, py = xy(dock)
            color = AMBER if route[-1] == dock and (not changed or repaired) else MUTED
            c.box(px - 12, py - 12, 24, 24, color, 5)
            c.text(px + 24, py, letter, 19, color)
            c.poly(
                [
                    (px + 3, py - 9),
                    (px - 6, py + 1),
                    (px, py + 1),
                    (px - 2, py + 9),
                    (px + 6, py - 2),
                    (px + 1, py - 2),
                ],
                BG,
            )
        trail = first[:stop] if repaired else []
        c.line([*(xy(p) for p in trail + route[: current + 1]), dot], MINT, 4)
        cursor(c, dot)
        caption = "Repaired route" if repaired else "New obstacle" if changed else "Planned route"
        c.footer((MINT, "Travelled"), (RED if changed and not repaired else AMBER, caption), i / 99)
        frames.append(c.finish())
    save("dstar-repair", frames, 80, 1300)


def converted():
    world, grid, data = load_map("scenes/world_12_11.yaml")
    route = plan(data, grid, axis="auto", search="dstar8")
    scale = 16.6
    width, height = world.width * world.resolution * scale, world.height * world.resolution * scale
    background = floorplan(world.blocked, (width, height))
    pts = [
        (26 + (x - world.x) * scale, 65 + height - (y - world.y) * scale) for x, y, _ in route.poses
    ]
    frames = []
    for last in np.linspace(0, len(pts) - 1, 114, dtype=int):
        c = Canvas()
        c.header("10", "Converted scene", "world_12_11")
        c.image.paste(background, (26 * S, 65 * S))
        seen = set(pts[: last + 1])
        for point in set(pts):
            c.dot(*point, 1.25, "#4D6882")
        c.line(pts[: last + 1], MINT, 2.2)
        for i, leg in enumerate(route.legs[:last]):
            if leg == "connector":
                c.line(pts[i : i + 2], AMBER, 2.8)
        cursor(c, pts[last])
        c.text(370, 95, "REACHABLE SAMPLES", 16, MUTED)
        c.text(365, 144, f"{len(seen)}", 46, WHITE, "bold")
        c.text(610, 149, f"/ {route.visited}", 25, MUTED, anchor="rm")
        c.box(370, 190, 240, 5, "#2D425D")
        c.box(370, 190, 240 * len(seen) / route.visited, 5, MINT)
        for j, (key, val) in enumerate(
            [
                ("Waypoints", len(pts)),
                ("Revisits", route.revisits),
                ("Length", f"{route.length:.1f} m"),
            ]
        ):
            c.text(370, 237 + 40 * j, key, 18, MUTED, "regular")
            c.text(610, 237 + 40 * j, val, 18, WHITE, anchor="rm")
        c.footer((MINT, "Coverage plan"), (AMBER, "Connector"), (last + 1) / len(pts))
        frames.append(c.finish())
    save("scene-coverage", frames, 80, 1500)


def archive_panel(name):
    msg, poses, stations = experiment(name)
    data = np.asarray(msg.data).reshape(-1, msg.info.width)
    rows, cols = np.nonzero(data == 0)
    left, bottom = cols.min() - 1, rows.min() - 1
    crop = data[bottom : rows.max() + 2, left : cols.max() + 2]
    h, w = crop.shape
    scale = min(480 / w, 344 / h)
    origin = msg.info.origin.position

    def point(x, y):
        return (
            255 + ((x - origin.x) / msg.info.resolution - left - w / 2) * scale,
            186 - ((y - origin.y) / msg.info.resolution - bottom - h / 2) * scale,
        )

    base = Canvas(510, 372)
    layer = floorplan(crop > 0, (w * scale, h * scale))
    base.image.paste(layer, ((510 * S - layer.width) // 2, (372 * S - layer.height) // 2))
    points = [point(p.pose.position.x, p.pose.position.y) for p in poses]
    return base.image, points, [point(*s) for s in stations]


def archive():
    panels = [archive_panel(name) for name in ("room", "costmap")]
    frames = []
    for frame in range(120):
        c = Canvas(1104, 486)
        for j, (layer, track, stations) in enumerate(panels):
            x = 28 + 538 * j
            title = "Room" if j == 0 else "Costmap"
            color = MINT if j == 0 else BLUE
            last = round(frame / 119 * (len(track) - 1))
            c.text(x, 34, title, 24, WHITE, "bold")
            c.text(x + 510, 34, f"{last + 1:,} / {len(track):,} poses", 19, color, anchor="rm")
            c.image.paste(layer, (x * S, 52 * S))
            line = [(x + u, 52 + v) for u, v in track[: last + 1]]
            c.line(line, color, 2.3 if j == 0 else 3)
            for u, v in stations:
                c.box(x + u - 5, 52 + v - 5, 10, 10, AMBER, 2, BG)
            cursor(c, line[-1], color)
            c.box(x, 430, 510, 3, "#253D56")
            c.box(x, 430, 510 * (last + 1) / len(track), 3, color)
            c.text(x, 457, "Recorded poses", 17, color)
            c.text(x + 510, 457, "4 stations", 17, AMBER, anchor="rm")
        frames.append(c.finish())
    save("archive-tracks", frames, 80, 1600)


if __name__ == "__main__":
    compare()
    repair()
    converted()
    archive()
