"""Closed-loop coverage with battery checks at completed waypoints."""

import math

from ranger_coverage.planner import DockPaths, Grid, Plan, Point


class Mission:
    """Keep the sweep cursor separate from the reversible trip to the charging pad."""

    def __init__(
        self,
        data,
        grid: Grid,
        route: Plan,
        stations: tuple[Point, ...],
        range_m,
        reserve,
        search="bfs",
        repair=None,
        dock_policy="network",
    ):
        if not math.isfinite(range_m) or range_m <= 0 or not 0 < reserve < 1:
            raise ValueError("Expected positive range and a reserve fraction in (0, 1)")
        self.range_m = range_m
        self.reserve = reserve
        self.points = [p[:2] for p in route.poses]
        graph = grid.graph(data, diagonal=search == "dstar8")
        # The coverage sweep visits every vertex in its connected component.
        index = {p: i for i, p in enumerate(self.points)}
        cells = {grid.world(c): c for c in graph if grid.world(c) in index}
        docks = []
        for station in stations:
            if not all(map(math.isfinite, station)):
                raise ValueError("Invalid station")
            point = min(cells, key=lambda p: math.dist(p, station))
            if math.dist(station, point) > 0.01:
                raise ValueError("Each live charging pad must coincide with a reachable sample")
            docks.append(cells[point])
        if not docks:
            raise ValueError("No charging pad configured")
        self.docks = DockPaths(graph, docks, search, dock_policy, repair)
        self.cells = [cells[p] for p in self.points]
        self.indices = {cell: index[p] for p, cell in cells.items()}
        self.reset()

    def reset(self):
        self.completed = 0
        self.recharges = 0
        self.phase = "idle"
        self.checkpoint = None
        self.trip = []
        self.targets = []
        self.restarting = False

    def home(self, i):
        return [self.indices[c] for c in self.docks.path(self.cells[i])]

    def distance(self, indices):
        return sum(
            math.dist(self.points[a], self.points[b])
            for a, b in zip(indices, indices[1:], strict=False)
        )

    def start(self, level, position):
        approach = math.dist(position, self.points[0])
        if not math.isfinite(approach) or approach + self.distance(self.home(0)) > self.available(
            level
        ):
            raise ValueError("Insufficient battery for approach and return")
        self.reset()
        self.phase = "sweeping"
        self.targets = [0]

    def available(self, level):
        if not 0 < level <= 1:
            raise ValueError("Invalid or empty battery")
        return (level - self.reserve) * self.range_m

    def next_cost(self):
        return self.distance([self.completed - 1, *self.home(self.completed)])

    def arrived(self, level):
        """Advance only after Nav2 confirms the whole current leg, with no misses."""
        if self.phase == "sweeping":
            self.completed += 1
            last = self.completed - 1
            if self.completed == len(self.points):
                self.phase = "parking"
                self.targets = self.home(last)[1:]
            elif self.available(level) < self.next_cost():
                self.checkpoint = last
                self.trip = self.home(last)
                if self.distance(self.trip) + self.next_cost() > self.available(1.0):
                    raise ValueError("Full battery cannot support a safe resume")
                self.phase = "returning"
                self.targets = self.trip[1:]
            else:
                self.targets = [self.completed]
        elif self.phase == "resuming":
            if self.available(level) < self.next_cost():
                if not self.restarting:
                    raise ValueError("Insufficient battery after returning to checkpoint")
                self.restarting = False
                if self.distance(self.trip) + self.next_cost() > self.available(1.0):
                    raise ValueError("Full battery cannot support a safe resume")
                self.phase = "returning"
                self.targets = self.trip[1:]
                if not self.targets:
                    self.phase = "charging"
                return
            self.phase = "sweeping"
            self.restarting = False
            self.checkpoint = None
            self.targets = [self.completed]
        elif self.phase in ("returning", "parking"):
            self.targets = []
        else:
            raise ValueError("Unexpected navigation result")
        if self.phase in ("returning", "parking") and not self.targets:
            self.phase = "charging" if self.phase == "returning" else "docking"

    def charged(self):
        if self.phase == "docking":
            self.phase = "complete"
        elif self.phase == "charging":
            self.recharges += 1
            self.phase = "resuming"
            self.targets = self.trip[-2::-1] or [self.checkpoint]
        else:
            raise ValueError("Unexpected charge confirmation")

    def restore(self, completed, recharges, level, position):
        """Restart at the last confirmed sample. Nav2 handles the new approach."""
        if not 0 < completed <= len(self.points):
            raise ValueError("No confirmed waypoint")
        last = completed - 1
        dock_path = self.home(last)
        cost = math.dist(position, self.points[last])
        # When restarting on the pad, follow the validated connector in reverse.
        on_pad = math.dist(position, self.points[dock_path[-1]]) <= 0.24
        self.reset()
        self.completed = completed
        self.recharges = recharges
        self.checkpoint = last
        self.trip = dock_path
        if completed == len(self.points):
            self.checkpoint = None
            if on_pad:
                self.phase = "docking"
            else:
                if math.dist(position, self.points[dock_path[-1]]) > self.available(level):
                    raise ValueError("Insufficient battery to park")
                self.phase = "parking"
                self.targets = [dock_path[-1]]
        elif on_pad:
            if self.distance(dock_path) + self.next_cost() > self.available(1.0):
                raise ValueError("Full battery cannot support a safe resume")
            self.phase = "charging"
        else:
            if cost + self.distance(dock_path) > self.available(level):
                raise ValueError("Insufficient battery to return to the checkpoint and pad")
            self.phase = "resuming"
            self.restarting = True
            self.targets = [last]
