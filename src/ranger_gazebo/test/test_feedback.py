import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from sensor_msgs.msg import Joy

from ranger_gazebo.controller import TRACK, WHEEL_RADIUS, WHEELBASE
from ranger_gazebo.feedback import axle_command, wheel_twist
from ranger_gazebo.teleop import command
from ranger_sim.model import World, wheel_commands


@pytest.mark.parametrize(
    "body", [(0.4, 0.0, 0.0), (0.0, 0.4, 0.0), (0.0, 0.0, -0.7), (-0.3, 0.12, 0.4)]
)
def test_encoder_twist(body):
    angles, rates = zip(
        *wheel_commands(*body, wheelbase=WHEELBASE, track=TRACK, radius=WHEEL_RADIUS), strict=True
    )
    assert wheel_twist(angles, rates, WHEELBASE, TRACK, WHEEL_RADIUS) == pytest.approx(body)


def test_virtual_axles_and_joystick_enable_button():
    assert axle_command(math.pi / 2, math.pi / 2, 0.3, WHEELBASE).linear.y == pytest.approx(0.3)
    assert axle_command(0.3, -0.3, 0.5, WHEELBASE).angular.z == pytest.approx(
        math.sin(0.3) / WHEELBASE
    )
    for msg in (
        Joy(),
        Joy(axes=[1.0] * 4, buttons=[0] * 5),
        Joy(axes=[math.nan] * 4, buttons=[1] * 5),
    ):
        assert command(msg, [1, 0, 3], 4, 0.4, 0.8).linear.x == 0.0
    msg = Joy(axes=[-1.0, 1.0, 0.0, 0.5], buttons=[1] * 5)
    cmd = command(msg, [1, 0, 3], 4, 0.4, 0.8)
    assert math.hypot(cmd.linear.x, cmd.linear.y) == pytest.approx(0.4)
    assert cmd.angular.z == pytest.approx(0.4)


def test_static_scenes_have_maps_and_free_spawns():
    root = Path(__file__).resolve().parents[1]
    scenes = list((root / "scenes").glob("*.sdf"))
    assert len(scenes) == 10
    catalog = list((root / "catalog").glob("*.sdf"))
    assert len(catalog) == 58
    for file in scenes + catalog:
        w = ET.parse(file).find("world")
        assert w.get("name") == "lab"
        assert w.find("plugin[@name='ignition::gazebo::systems::Imu']") is not None
        assert not w.findall(".//model//plugin")
    for file in scenes:
        world = World(file.with_suffix(".yaml"))
        x, y = round(-world.x / world.resolution), round(-world.y / world.resolution)
        assert not world.blocked[y - 8 : y + 8, x - 8 : x + 8].any()
