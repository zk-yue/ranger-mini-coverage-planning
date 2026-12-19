"""Differential search, direction and durable route tests."""

import numpy as np
import pytest

from ranger_coverage import storage
from ranger_coverage.dstar import DStarLite
from ranger_coverage.planner import DockPaths, Grid, dock_routes, plan

GRID = Grid(1, (0, 0, 0), spacing=1, clearance=0)


def test_dstar_repairs_edges_and_changed_goals():
    rng = np.random.default_rng(53)
    data = np.zeros((12, 14), dtype=np.int8)
    search = DStarLite({}, [])
    for i in range(80):
        x, y = rng.integers(0, [14, 12])
        data[y, x] = 100 - data[y, x]
        graph = GRID.graph(data)
        goals = [(0, 0), (13, 11)] if i % 7 else [(1, 3)]
        goals = [g for g in goals if g in graph]
        distances, _ = dock_routes(graph, goals)
        start = list(graph)[i % len(graph)]
        search.update(graph, goals)
        path = search.path(start)
        assert len(path) - 1 == distances.get(start, -1)
        assert all(b in graph[a] for a, b in zip(path, path[1:], strict=False))
        if i % 9 == 0:
            assert search.field()[0] == distances


def test_euclidean_ranking_still_respects_obstacles():
    data = np.zeros((5, 6), dtype=np.int8)
    data[:4, 1] = 100
    graph = GRID.graph(data)
    stations = [(2, 0), (0, 4)]
    direct = DockPaths(graph, stations, "dstar", "euclidean")
    network = DockPaths(graph, stations, "bfs", "network")
    path = direct.path((0, 0))
    assert path[-1] == stations[0] and len(path) == 11
    assert network.path((0, 0))[-1] == stations[1]
    assert all(b in graph[a] for a, b in zip(path, path[1:], strict=False))


def test_sweep_axis_and_shortest_choice():
    data = np.zeros((4, 6), dtype=np.int8)
    data[1:3, 2] = 100
    h, v, auto = [
        plan(data, GRID, axis=a, search="dstar") for a in ("horizontal", "vertical", "auto")
    ]
    assert h.poses[1][:2] == (1.5, 0.5)
    assert v.poses[1][:2] == (0.5, 1.5)
    assert auto.visited == h.visited == v.visited == 22
    assert auto.length == min(h.length, v.length)
    assert plan(data, GRID, stations=((0.5, 0.5),), battery_steps=20, search="dstar").recharges > 0
    for kwargs in ({"axis": "bad"}, {"search": "bad"}):
        with pytest.raises(ValueError):
            plan(data, GRID, **kwargs)


def test_saved_routes_require_current_map_and_checked_edges(tmp_path):
    data = np.zeros((1, 4), dtype=np.int8)
    result = plan(data, GRID)
    file = tmp_path / "route.json"
    identity = storage.map_id("map", GRID, data)
    storage.write(file, dict(id=identity, version=1, poses=result.poses))
    saved = storage.read(file, identity)
    assert storage.replay(saved, data, GRID, result) == result
    with pytest.raises(ValueError):
        storage.read(file, storage.map_id("other", GRID, data))
    saved["poses"][0], saved["poses"][1] = saved["poses"][1], saved["poses"][0]
    with pytest.raises(ValueError, match="Unsafe"):
        storage.replay(saved, data, GRID, result)
    saved["poses"][1][2] = float("nan")
    with pytest.raises(ValueError):
        storage.replay(saved, data, GRID, result)


def test_eight_neighbor_costs_and_safe_corners():
    data = np.zeros((3, 3), dtype=np.int8)
    graph = GRID.graph(data, diagonal=True)
    search = DStarLite(graph, [(2, 2)], diagonal=True)
    assert search.path((0, 0)) == [(0, 0), (1, 1), (2, 2)]
    assert search.g[0, 0] == 28
    data[0, 1] = 100
    graph = GRID.graph(data, diagonal=True)
    search.update(graph, [(2, 2)])
    assert search.path((0, 0))[1] == (0, 1)
    assert search.g[0, 0] == 34
    assert plan(data, GRID, stations=((0.5, 0.5),), battery_steps=12, search="dstar8").visited == 8


@pytest.mark.parametrize(("name", "size"), [("room", 1138), ("costmap", 165)])
def test_historical_recording(name, size):
    from ranger_coverage.history import experiment

    grid, poses, stations = experiment(name)
    assert len(stations) == 4
    assert len(poses) == size
    assert len(grid.data) == grid.info.width * grid.info.height
    assert all(p.header.frame_id == "map" for p in poses)


def test_checkpoint_cannot_replace_saved_route(tmp_path):
    storage.validate_paths(tmp_path / "path.json", "")
    with pytest.raises(ValueError, match="distinct"):
        storage.validate_paths(tmp_path / "path.json", tmp_path / "sub" / ".." / "path.json")


def test_overlay_separates_connectors_and_dock_legs():
    from std_msgs.msg import Header
    from visualization_msgs.msg import Marker

    from ranger_coverage.markers import overlays

    data = np.array([[0, 0, 0], [100, 0, 100], [0, 0, 0]])
    stations = ((0.5, 0.5),)
    route = plan(data, GRID, stations=stations, battery_steps=9)
    assert len(route.legs) == len(route.poses) - 1
    assert set(route.legs) == {"sweep", "connector", "dock"}
    header = Header(frame_id="map")
    pads, links, detours = overlays(header, stations, route).markers
    assert len(pads.points) == 1
    assert len(links.points) == 2 * route.legs.count("connector")
    assert len(detours.points) == 2 * route.legs.count("dock")
    assert all(m.action == Marker.DELETE for m in overlays(header).markers)


def test_unknown_filter_preserves_border_and_obstacle_components():
    from ranger_coverage.planner import fill_enclosed_unknown

    data = np.zeros((6, 7), dtype=np.int8)
    data[0, 0] = data[1, 1] = data[4, 1] = data[4, 5] = -1
    data[3, 4] = 100
    expected = data.copy()
    expected[4, 1] = 0
    assert np.array_equal(fill_enclosed_unknown(data, 20), expected)
    assert data[4, 1] == -1
