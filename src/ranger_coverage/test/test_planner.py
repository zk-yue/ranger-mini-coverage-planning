import math
from collections import deque

import numpy as np
import pytest

from ranger_coverage.planner import Grid, plan

UNIT = Grid(1, (0, 0, 0), spacing=1, clearance=0)


def test_sweep_order_and_yaw():
    result = plan(np.zeros((2, 3)), UNIT)
    assert result.poses == [
        (0.5, 0.5, 0),
        (1.5, 0.5, 0),
        (2.5, 0.5, math.pi / 2),
        (2.5, 1.5, math.pi),
        (1.5, 1.5, math.pi),
        (0.5, 1.5, math.pi),
    ]
    assert (result.visited, result.skipped) == (6, 0)


def test_rotated_origin_and_non_square_map():
    grid = Grid(0.1, (-1, 2, math.pi / 2), spacing=0.1, clearance=0)
    result = plan(np.zeros((1, 3)), grid, start=(-1, 2))
    assert result.poses[0] == pytest.approx((-1.05, 2.05, math.pi / 2))
    assert result.poses[-1] == pytest.approx((-1.05, 2.25, math.pi / 2))


@pytest.mark.parametrize("obstacle", [-1, 21, 100])
def test_blocked_segment_between_free_endpoints(obstacle):
    grid = Grid(1, (0, 0, 0), spacing=3, clearance=0)
    result = plan(np.array([[0, obstacle, 0, 0]]), grid)
    assert (result.visited, result.skipped) == (1, 1)


def test_clearance_includes_segment_and_map_boundary():
    data = np.zeros((3, 7))
    grid = Grid(1, (0, 0, 0), spacing=4, clearance=1)
    assert plan(data, grid).visited == 2
    data[0, 3] = -1
    assert plan(data, grid).visited == 1
    with pytest.raises(ValueError, match="No traversable"):
        plan(data[:2], grid)


def test_dead_end_needs_backtracking():
    data = np.array([[0, 0, 0], [100, 0, 100], [0, 0, 0]])
    result = plan(data, UNIT)
    assert result.visited == 7
    assert len(result.poses) > 7


def test_random_maps_cover_exact_reachable_component():
    rng = np.random.default_rng(42)
    for _ in range(40):
        data = rng.choice([0, -1, 100], size=(11, 17), p=[0.7, 0.15, 0.15])
        data[0, 0] = 0
        queue = deque([(0, 0)])
        reachable = {(0, 0)}
        while queue:
            x, y = queue.popleft()
            for a, b in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]:
                if (a, b) in reachable or not (0 <= a < 17 and 0 <= b < 11):
                    continue
                if data[b, a] == 0:
                    reachable.add((a, b))
                    queue.append((a, b))
        result = plan(data, UNIT)
        cells = [(int(x), int(y)) for x, y, _ in result.poses]
        assert set(cells) == reachable
        assert result.visited == len(reachable)
        assert result.visited + result.skipped == np.count_nonzero(data == 0)
        for i in range(1, len(cells)):
            assert math.dist(cells[i - 1], cells[i]) == 1


def test_dock_detour_and_resume():
    result = plan(np.zeros((2, 3)), UNIT, stations=((0.5, 0.5),), battery_steps=6)
    assert result.visited == 6
    assert result.poses[-1][:2] == (0.5, 0.5)
    # A second row increases the return cost on a longer sweep.
    result = plan(np.zeros((3, 3)), UNIT, stations=((0.5, 0.5),), battery_steps=8)
    assert result.recharges >= 1
    last = 0
    for i, pose in enumerate(result.poses):
        assert i - last <= 8
        if pose[:2] == (0.5, 0.5):
            last = i
    assert last == len(result.poses) - 1


def test_docks_must_be_reachable_within_budget():
    with pytest.raises(ValueError, match="Battery range"):
        plan(np.zeros((1, 4)), UNIT, stations=((0.5, 0.5),), battery_steps=5)
    with pytest.raises(ValueError, match="No charging"):
        plan(np.array([[0, -1, 0]]), UNIT, stations=((2.5, 0.5),), battery_steps=5)
    with pytest.raises(ValueError, match="Configure stations"):
        plan(np.zeros((2, 2)), UNIT, battery_steps=1)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"resolution": 0},
        {"spacing": -1},
        {"clearance": -1},
        {"free_threshold": 100},
        {"spacing": math.nan},
    ],
)
def test_invalid_geometry(kwargs):
    with pytest.raises(ValueError):
        Grid(**{"resolution": 1, "origin": (0, 0, 0), **kwargs})


def test_map_frame_bounds_and_fixed_yaw():
    grid = Grid(1, (2, 0, math.pi / 2), spacing=1, clearance=0, bounds=(0, 1, 2, 4))
    result = plan(np.zeros((5, 5)), grid, fixed_yaw=0.0)
    assert result.visited == 6 and result.skipped == 0
    assert result.revisits == 0 and result.length == pytest.approx(5)
    assert all(0 <= x <= 2 and 1 <= y <= 4 and yaw == 0 for x, y, yaw in result.poses)


def test_bounds_preserve_clearance_and_disconnect_outside_connectors():
    data = np.zeros((4, 5))
    data[0, 2] = 100
    grid = Grid(1, (0, 0, 0), spacing=1, clearance=0, bounds=(0, 0, 5, 1))
    result = plan(data, grid)
    assert (result.visited, result.skipped) == (2, 2)
    # A blocked pixel outside the selected row still intersects the footprint.
    grid = Grid(1, (0, 0, 0), spacing=1, clearance=1, bounds=(0, 1, 5, 2))
    with pytest.raises(ValueError, match="No traversable"):
        plan(data, grid)


@pytest.mark.parametrize("bounds", [(1, 2), (0, 0, 0, 1), (0, 1, 1, 0), (0, 0, 1, math.nan)])
def test_invalid_bounds(bounds):
    with pytest.raises(ValueError, match="bounds"):
        Grid(1, (0, 0, 0), bounds=bounds)


def test_invalid_heading_and_connector_statistics():
    data = np.array([[0, 0, 0], [100, 0, 100], [0, 0, 0]])
    with pytest.raises(ValueError, match="heading"):
        plan(data, UNIT, fixed_yaw=math.inf)
    result = plan(data, UNIT)
    assert result.length == len(result.poses) - 1
    assert result.revisits == len(result.poses) - 7 > 0
