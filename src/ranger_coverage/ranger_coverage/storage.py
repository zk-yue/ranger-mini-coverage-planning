"""Portable route and checkpoint files. Never deserialize executable objects."""

import hashlib
import json
import math
import os
import tempfile
from dataclasses import asdict
from pathlib import Path

from ranger_coverage.planner import Plan


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def map_id(frame, grid, data):
    return digest([frame, asdict(grid), data.shape, hashlib.sha256(data.tobytes()).hexdigest()])


def write(path, document):
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as f:
        try:
            json.dump(document, f, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
            os.replace(f.name, path)
        finally:
            Path(f.name).unlink(missing_ok=True)


def read(path, identity):
    path = Path(path).expanduser()
    if path.stat().st_size > 64 * 1024**2:
        raise ValueError("File exceeds 64 MiB")
    doc = json.loads(path.read_text())
    if not isinstance(doc, dict) or doc.get("id") != identity or doc.get("version") != 1:
        raise ValueError("Map, configuration or file version mismatch")
    return doc


def replay(document, data, grid, reference, diagonal=False):
    """Accept a different order only if all cells and edges remain traversable."""
    raw = document.get("poses")
    if not isinstance(raw, list) or not raw or len(raw) > 2 * len(reference.poses):
        raise ValueError("Invalid route size")
    poses = []
    for row in raw:
        if (
            not isinstance(row, list)
            or len(row) != 3
            or not all(type(v) in (float, int) and abs(v) < 1e12 and math.isfinite(v) for v in row)
        ):
            raise ValueError("Invalid pose")
        poses.append(tuple(map(float, row)))
    graph = grid.graph(data, diagonal=diagonal)
    cells = {grid.world(c): c for c in graph}
    expected = {p[:2] for p in reference.poses}
    if {p[:2] for p in poses} != expected:
        raise ValueError("Saved path does not cover this connected component")
    route = [cells[p[:2]] for p in poses]
    if any(v not in graph[u] for u, v in zip(route, route[1:], strict=False)):
        raise ValueError("Unsafe path segment")
    if poses == reference.poses:
        return reference
    return Plan(poses, len(expected), reference.skipped, reference.recharges)


def validate_paths(route, checkpoint):
    if checkpoint and Path(route).expanduser().resolve() == Path(checkpoint).expanduser().resolve():
        raise ValueError("route_file and checkpoint_file must be distinct")
