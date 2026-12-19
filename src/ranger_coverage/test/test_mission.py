"""Live route decisions and checkpoint isolation from dock travel."""

import numpy as np
import pytest

from ranger_coverage.mission import Mission
from ranger_coverage.planner import Grid, plan


def aisle(stations=((0.5, 0.5),), range_m=10.0):
    data = np.zeros((1, 4), dtype=np.int8)
    grid = Grid(1, (0, 0, 0), spacing=1, clearance=0)
    return Mission(data, grid, plan(data, grid), stations, range_m, 0.1)


def test_round_trip_retraces_checkpoint_then_parks():
    m = aisle()
    m.start(0.8, (0.5, 0.5))
    for i in range(3):
        assert m.targets == [i]
        m.arrived(0.8 - 0.2 * i)
    assert (m.phase, m.targets, m.completed, m.checkpoint) == ("returning", [1, 0], 3, 2)
    m.arrived(0.2)
    assert m.phase == "charging" and not m.targets
    m.charged()
    assert (m.phase, m.targets, m.recharges) == ("resuming", [1, 2], 1)
    m.arrived(0.8)
    assert (m.phase, m.completed, m.targets, m.checkpoint) == ("sweeping", 3, [3], None)
    m.arrived(0.7)
    assert (m.phase, m.targets) == ("parking", [2, 1, 0])
    m.arrived(0.4)
    assert m.phase == "docking" and not m.targets
    m.charged()
    assert (m.phase, m.completed, m.recharges) == ("complete", 4, 1)
    m.start(1.0, (0.5, 0.5))
    assert (m.completed, m.recharges, m.targets) == (0, 0, [0])


def test_nearest_station_and_zero_length_detour():
    m = aisle(((0.5, 0.5), (3.5, 0.5)))
    assert m.home(2) == [2, 3]
    m.start(0.2, (0.5, 0.5))
    m.arrived(0.2)
    assert m.phase == "charging" and m.checkpoint == 0
    m.charged()
    assert m.targets == [0]
    m.arrived(1.0)
    for level in (0.9, 0.8, 0.7):
        m.arrived(level)
    assert m.phase == "docking"


@pytest.mark.parametrize("stations", [(), ((0.55, 0.5),), ((np.nan, 0.5),)])
def test_invalid_pad(stations):
    with pytest.raises(ValueError):
        aisle(stations)


def test_reject_insufficient_approach_and_impossible_resume():
    m = aisle(range_m=3)
    with pytest.raises(ValueError, match="approach"):
        m.start(0.5, (2.5, 0.5))
    m.start(1.0, (0.5, 0.5))
    m.arrived(1.0)
    with pytest.raises(ValueError, match="safe resume"):
        m.arrived(0.65)
