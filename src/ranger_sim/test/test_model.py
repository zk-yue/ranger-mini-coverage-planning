import math
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import pytest

from ranger_sim.model import (
    TRACK,
    WHEEL_RADIUS,
    WHEELBASE,
    WHEELS,
    World,
    integrate,
    wheel_commands,
)


@pytest.mark.parametrize(
    "velocity", [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, 0, 1), (0.2, -0.1, -0.8), (0, 0, 0)]
)
def test_steering_and_drive_reconstruct_body_velocity(velocity):
    vx, vy, omega = velocity
    wheels = list(wheel_commands(*velocity))
    assert len(wheels) == 4
    for i, (angle, speed) in enumerate(wheels):
        x = WHEELBASE / 2 if i < 2 else -WHEELBASE / 2
        y = TRACK / 2 if i % 2 == 0 else -TRACK / 2
        assert abs(angle) <= math.pi / 2
        assert math.cos(angle) * speed * WHEEL_RADIUS == pytest.approx(vx - omega * y)
        assert math.sin(angle) * speed * WHEEL_RADIUS == pytest.approx(vy + omega * x)


def test_urdf_matches_kinematic_model():
    robot = ElementTree.parse(Path(__file__).parents[1] / "urdf/ranger.urdf")
    for i, wheel in enumerate(WHEELS):
        origin = robot.find(f"joint[@name='{wheel}_steering_joint']/origin")
        x, y, _ = map(float, origin.attrib["xyz"].split())
        assert x == (WHEELBASE / 2 if i < 2 else -WHEELBASE / 2)
        assert y == (TRACK / 2 if i % 2 == 0 else -TRACK / 2)
        shape = robot.find(f"link[@name='{wheel}_wheel']/visual/geometry/cylinder")
        assert float(shape.attrib["radius"]) == WHEEL_RADIUS


def test_body_velocity_to_world():
    pose = integrate((0, 0, math.pi / 2), (1, -2, 0), 0.2)
    assert pose == pytest.approx((0.4, 0.2, math.pi / 2))


def test_scan_and_collision(tmp_path):
    data = np.full((30, 40), 255, np.uint8)
    data[5, :] = 0
    data[:, 25] = 128
    (tmp_path / "test.pgm").write_bytes(b"P5\n# scene\n40 30\n255\n" + data.tobytes())
    config = tmp_path / "world.yaml"
    config.write_text(
        "image: test.pgm\nresolution: 0.1\norigin: [-1, -1, 0]\nnegate: 0\nfree_thresh: 0.196\n"
    )
    world = World(config)
    assert world.clear(0, 0)
    assert not world.clear(1.3, 0)
    assert not world.clear(-1.1, 0)
    ranges = world.scan(0, 0, 0)
    assert ranges[180] == pytest.approx(1.5, abs=0.06)
    assert ranges[270] == pytest.approx(1.4, abs=0.06)
    assert world.scan(0, 0, math.pi / 2)[180] == pytest.approx(ranges[270])
