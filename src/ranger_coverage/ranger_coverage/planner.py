"""Deterministic coverage on a static OccupancyGrid, independent of ROS."""

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from ranger_coverage.dstar import DStarLite

Cell = tuple[int, int]
Point = tuple[float, float]
Graph = dict[Cell, list[Cell]]


def fill_enclosed_unknown(data, threshold):
    """For historical previews, fill only unknown islands surrounded by free cells."""
    import cv2

    if data.ndim != 2 or not data.size:
        raise ValueError("Expected a non-empty 2D occupancy grid")
    occupied = data > threshold
    count, regions = cv2.connectedComponents(
        ((data < 0) | occupied).astype(np.uint8), connectivity=8
    )
    fill = np.ones(count, dtype=bool)
    fill[0] = False
    fill[regions[[0, -1], :]] = False
    fill[regions[:, [0, -1]]] = False
    fill[regions[occupied]] = False
    return np.where(fill[regions], 0, data)


@dataclass(frozen=True)
class Grid:
    resolution: float
    origin: tuple[float, float, float]  # x, y, yaw
    spacing: float = 0.65
    clearance: float = 0.40
    free_threshold: int = 20
    bounds: tuple[float, ...] = ()  # Optional map-frame sample window (xmin, ymin, xmax, ymax).

    def __post_init__(self):
        if not all(
            map(math.isfinite, (*self.origin, self.resolution, self.spacing, self.clearance))
        ):
            raise ValueError("Grid dimensions and origin must be finite")
        if self.resolution <= 0 or self.spacing <= 0 or self.clearance < 0:
            raise ValueError("Invalid resolution, spacing or clearance")
        if not 0 <= self.free_threshold < 100:
            raise ValueError("free_threshold must be in [0, 99]")
        if self.bounds and (
            len(self.bounds) != 4
            or not all(map(math.isfinite, self.bounds))
            or self.bounds[0] >= self.bounds[2]
            or self.bounds[1] >= self.bounds[3]
        ):
            raise ValueError("Expected ordered, finite bounds [xmin, ymin, xmax, ymax]")

    def world(self, cell: Cell) -> Point:
        x, y = ((v + 0.5) * self.resolution for v in cell)
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        return ox + c * x - s * y, oy + s * x + c * y

    def graph(self, data: np.ndarray, diagonal=False) -> Graph:
        """Check the entire swept square along each edge, including both endpoints."""
        if data.ndim != 2 or not data.size:
            raise ValueError("Expected a non-empty 2D occupancy grid")
        height, width = data.shape
        step = max(1, round(self.spacing / self.resolution))
        pad = math.ceil(self.clearance / self.resolution)
        xs = range(pad, width - pad, step)
        ys = range(pad, height - pad, step)
        if len(xs) * len(ys) > 250_000:
            raise ValueError("Too many candidate cells, increase spacing")
        blocked = (data < 0) | (data > self.free_threshold)
        # Summed-area table for constant-time collision checks on axis-aligned segments.
        sums = np.zeros((height + 1, width + 1), dtype=np.int32)
        np.cumsum(blocked, axis=0, out=sums[1:, 1:])
        np.cumsum(sums, axis=1, out=sums)

        def clear(a, b):
            left, bottom = a[0] - pad, a[1] - pad
            right, top = b[0] + pad + 1, b[1] + pad + 1
            return sums[top, right] - sums[top, left] == sums[bottom, right] - sums[bottom, left]

        edges: Graph = {}
        for y in ys:
            for x in xs:
                cell = (x, y)
                if self.bounds:
                    xmin, ymin, xmax, ymax = self.bounds
                    wx, wy = self.world(cell)
                    if not (xmin <= wx <= xmax and ymin <= wy <= ymax):
                        continue
                if not clear(cell, cell):
                    continue
                edges[cell] = []
                for other in ((x - step, y), (x, y - step)):
                    if other in edges and clear(other, cell):
                        edges[other].append(cell)
                        edges[cell].append(other)
        if diagonal:
            # Require the complete swept rectangle, including both flank cells.
            for x, y in edges:
                for dx in (-step, step):
                    other = (x + dx, y + step)
                    if (
                        other in edges
                        and (x + dx, y) in edges
                        and (x, y + step) in edges
                        and clear((min(x, x + dx), y), (max(x, x + dx), y + step))
                    ):
                        edges[x, y].append(other)
                        edges[other].append((x, y))
        return edges


@dataclass(frozen=True)
class Plan:
    poses: list[tuple[float, float, float]]
    visited: int
    skipped: int
    recharges: int
    legs: tuple[str, ...] = ()  # One label per edge, independent of the waypoint heading.

    @property
    def length(self) -> float:
        """Length in meters between samples, including connectors and dock detours."""
        return sum(
            math.dist(a[:2], b[:2]) for a, b in zip(self.poses, self.poses[1:], strict=False)
        )

    @property
    def revisits(self) -> int:
        return len(self.poses) - self.visited


def _nearest_unvisited(graph: Graph, start: Cell, visited: set[Cell]) -> list[Cell]:
    """At dead ends, find a shortest connector without jumping over obstacles."""
    queue = deque([start])
    parent = {start: start}
    while queue:
        current = queue.popleft()
        if current not in visited:
            path = []
            while current != start:
                path.append(current)
                current = parent[current]
            return path[::-1]
        for neighbor in graph[current]:
            if neighbor not in parent:
                parent[neighbor] = current
                queue.append(neighbor)
    return []


def _sweep(graph: Graph, start: Cell, axis: str, search: str) -> tuple[list[Cell], list[str]]:
    if axis not in ("horizontal", "vertical", "auto"):
        raise ValueError("Expected horizontal, vertical or auto sweep")
    if search not in ("bfs", "dstar", "dstar8"):
        raise ValueError("Expected bfs, dstar or dstar8 search")
    if axis == "auto":
        candidates = (_sweep(graph, start, a, search) for a in ("horizontal", "vertical"))
        return min(candidates, key=lambda pair: len(pair[0]))
    primary = int(axis == "vertical")
    cross = 1 - primary
    unvisited = set(graph) - {start}
    repair = None
    route = [start]
    legs = []
    visited = {start}
    direction = 1
    while len(visited) < len(graph):
        current = route[-1]
        choices = [
            cell
            for cell in graph[current]
            if cell in unvisited and (cell[0] == current[0] or cell[1] == current[1])
        ]
        if choices:
            # Reverse at the end of each row or column.
            forward = [c for c in choices if (c[primary] - current[primary]) * direction > 0]
            along = [c for c in choices if c[cross] == current[cross]]
            segment = [max(forward or along or choices, key=lambda c: c[cross])]
        else:
            if search in ("dstar", "dstar8"):
                if repair is None:
                    repair = DStarLite(graph, unvisited, current, diagonal=search == "dstar8")
                else:
                    repair.update(graph, unvisited)
                segment = repair.path(current)[1:]
            else:
                segment = _nearest_unvisited(graph, current, visited)
            if not segment:
                break
        legs.extend(["sweep" if choices else "connector"] * len(segment))
        for cell in segment:
            if cell[cross] != route[-1][cross]:
                direction *= -1
            route.append(cell)
            visited.add(cell)
            unvisited.discard(cell)
    return route, legs


def dock_routes(graph: Graph, stations: list[Cell], search="bfs", repair=None):
    """Multi-source BFS gives the nearest dock and the reserve needed at each cell."""
    if search in ("dstar", "dstar8"):
        if repair is None:
            repair = DStarLite(graph, stations, diagonal=search == "dstar8")
        else:
            repair.update(graph, stations)
        return repair.field()
    queue = deque(stations)
    distance = dict.fromkeys(stations, 0)
    toward = {}
    while queue:
        cell = queue.popleft()
        for other in graph[cell]:
            if other not in distance:
                toward[other] = cell
                distance[other] = distance[cell] + 1
                queue.append(other)
    return distance, toward


class DockPaths:
    """Rank docks by route length or Euclidean distance, always travel on checked edges."""

    def __init__(self, graph, stations, search, policy, repair=None):
        self.fields = {}
        if policy == "network":
            self.distance, toward = dock_routes(graph, stations, search, repair)
            self.fields[None] = toward
            self.selection = {}
        elif policy == "euclidean":
            self.distance = {}
            self.selection = {}
            for dock in stations:
                distance, toward = dock_routes(graph, [dock], search)
                self.fields[dock] = toward
                for cell, steps in distance.items():
                    if cell not in self.selection or math.dist(cell, dock) < math.dist(
                        cell, self.selection[cell]
                    ):
                        self.selection[cell] = dock
                        self.distance[cell] = steps
        else:
            raise ValueError("Expected network or euclidean dock policy")

    def path(self, cell):
        toward = self.fields[self.selection.get(cell)]
        route = [cell]
        while route[-1] in toward:
            route.append(toward[route[-1]])
        return route


def _add_charging(graph, route, legs, stations, budget, search, policy):
    docks = DockPaths(graph, stations, search, policy)
    distance = docks.distance
    weighted = search == "dstar8"
    if weighted:
        budget *= 10
    if route[0] not in distance or distance[route[0]] > budget:
        raise ValueError("No charging station within initial range")
    remaining = budget
    result = [route[0]]
    charges = 0
    labels = []
    for target, leg in zip(route[1:], legs, strict=True):
        current = result[-1]
        step = (
            (14 if current[0] != target[0] and current[1] != target[1] else 10) if weighted else 1
        )
        if remaining < step + distance[target]:
            detour = docks.path(current)
            remaining = budget - distance[current]
            if remaining < step + distance[target]:
                raise ValueError("Battery range insufficient to resume coverage and reach a dock")
            result.extend(detour[1:] + detour[:-1][::-1])
            labels.extend(["dock"] * (2 * (len(detour) - 1)))
            charges += 1
        result.append(target)
        labels.append(leg)
        remaining -= step
    result.extend(docks.path(result[-1])[1:])
    labels.extend(["dock"] * (len(result) - 1 - len(labels)))
    return result, charges, labels


def plan(
    data: np.ndarray,
    grid: Grid,
    start: Point = (0.0, 0.0),
    stations: tuple[Point, ...] = (),
    battery_steps: int = 0,
    fixed_yaw: float | None = None,
    axis: str = "horizontal",
    search: str = "bfs",
    dock_policy: str = "network",
) -> Plan:
    if fixed_yaw is not None and not math.isfinite(fixed_yaw):
        raise ValueError("Expected finite waypoint heading")
    graph = grid.graph(data, diagonal=search == "dstar8")
    if not graph:
        raise ValueError("No traversable cells with the requested clearance")

    def nearest(point):
        if not all(map(math.isfinite, point)):
            raise ValueError("Invalid coordinates")
        return min(graph, key=lambda cell: math.dist(grid.world(cell), point))

    route, legs = _sweep(graph, nearest(start), axis, search)
    visited = len(set(route))
    charges = 0
    if battery_steps < 0 or bool(stations) != bool(battery_steps):
        raise ValueError("Configure stations and positive battery_steps together")
    if stations:
        docks = [nearest(p) for p in stations]
        if any(
            math.dist(grid.world(d), p) > grid.spacing for d, p in zip(docks, stations, strict=True)
        ):
            raise ValueError("Station too far from traversable cells")
        route, charges, legs = _add_charging(
            graph, route, legs, docks, battery_steps, search, dock_policy
        )
    points = [grid.world(cell) for cell in route]
    poses = []
    yaw = grid.origin[2]
    for i, (x, y) in enumerate(points):
        if i + 1 < len(points):
            nx, ny = points[i + 1]
            yaw = math.atan2(ny - y, nx - x)
        poses.append((x, y, yaw if fixed_yaw is None else fixed_yaw))
    return Plan(poses, visited, len(graph) - visited, charges, tuple(legs))
