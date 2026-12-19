"""Incremental D* Lite for undirected grids with optional 10/14 diagonal costs."""

from heapq import heappop, heappush
from math import inf


class DStarLite:
    """Search backwards from one or more goals. Reuse labels across starts and edits."""

    def __init__(self, graph, goals, start=None, diagonal=False):
        self.diagonal = diagonal
        self.step = None
        self.graph = {}
        self.goals = set()
        self.g = {}
        self.rhs = {}
        self.queue = []
        self.keys = {}
        self.start = start
        self.km = 0
        self.update(graph, goals)

    def heuristic(self, a, b):
        # A single grid edge may span several map pixels.
        if a is None or self.step is None:
            return 0
        dx, dy = abs(a[0] - b[0]) // self.step, abs(a[1] - b[1]) // self.step
        return 10 * max(dx, dy) + 4 * min(dx, dy) if self.diagonal else dx + dy

    def cost(self, a, b):
        if not self.diagonal:
            return 1
        return 14 if a[0] != b[0] and a[1] != b[1] else 10

    def key(self, cell):
        best = min(self.g.get(cell, inf), self.rhs.get(cell, inf))
        return best + self.heuristic(self.start, cell) + self.km, best

    def relax(self, cell):
        if cell in self.goals:
            value = 0
        else:
            value = min(
                (self.cost(cell, n) + self.g.get(n, inf) for n in self.graph.get(cell, ())),
                default=inf,
            )
        self.rhs[cell] = value
        self.keys.pop(cell, None)
        if value != self.g.get(cell, inf):
            self.keys[cell] = self.key(cell)
            heappush(self.queue, (self.keys[cell], cell))

    def update(self, graph, goals):
        """Repair changed edges and insert/remove goals without discarding other costs."""
        step = next(
            (
                max(abs(x - u), abs(y - v))
                for (x, y), neighbors in graph.items()
                for u, v in neighbors
            ),
            None,
        )
        if self.step is not None and step and step != self.step:
            self.graph.clear()
            self.goals.clear()
            self.g.clear()
            self.rhs.clear()
            self.queue.clear()
            self.keys.clear()
        self.step = step or self.step
        active = set(goals).intersection(graph)
        changed = active ^ self.goals
        edges = {c: tuple(v) for c, v in graph.items()}
        changed.update(
            c for c in self.graph.keys() | edges.keys() if self.graph.get(c) != edges.get(c)
        )
        self.graph, self.goals = edges, active
        for c in changed:
            self.relax(c)

    def compute(self, target=None):
        while self.queue:
            old, u = self.queue[0]
            if (
                target is not None
                and old >= self.key(target)
                and (self.g.get(target, inf) == self.rhs.get(target, inf))
            ):
                break
            heappop(self.queue)
            if self.keys.get(u) != old:
                continue
            del self.keys[u]
            if old < self.key(u):
                self.relax(u)
                continue
            if self.g.get(u, inf) > self.rhs[u]:
                self.g[u] = self.rhs[u]
            else:
                self.g.pop(u, None)
                self.relax(u)
            for v in self.graph.get(u, ()):
                self.relax(v)

    def successor(self, cell):
        return min(self.graph[cell], key=lambda n: self.cost(cell, n) + self.g.get(n, inf))

    def path(self, start):
        self.km += self.heuristic(self.start, start)
        self.start = start
        self.compute(start)
        if start not in self.g:
            return []
        route = [start]
        while route[-1] not in self.goals:
            route.append(self.successor(route[-1]))
        return route

    def field(self):
        self.compute()
        return self.g.copy(), {c: self.successor(c) for c in self.g if c not in self.goals}
