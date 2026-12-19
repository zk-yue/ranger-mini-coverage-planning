"""Verify wheel commands, model geometry and the shared Gazebo/Nav2 lab."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import xacro
import yaml

from ranger_gazebo.controller import (
    DRIVE,
    SPEED_LIMIT,
    STEER_LIMIT,
    STEERING,
    TRACK,
    WHEEL_RADIUS,
    WHEELBASE,
    targets,
)
from ranger_sim.model import World

ROOT = Path(__file__).resolve().parents[1]
CORNERS = [(x, y) for x in (WHEELBASE / 2, -WHEELBASE / 2) for y in (TRACK / 2, -TRACK / 2)]


@pytest.mark.parametrize(
    "twist",
    [
        (0.4, 0, 0),
        (-0.4, 0, 0),
        (0, 0.4, 0),
        (0, 0, 0.8),
        (-0.22, 0.075, 0.66),
        (1.6, 0.2, 3.1),  # Saturation must scale all wheel rates equally.
    ],
)
def test_contact_velocities_after_alignment(twist):
    vx, vy, yaw_rate = twist
    expected = [(vx - y * yaw_rate, vy + x * yaw_rate) for x, y in CORNERS]
    scale = max(1, max(math.hypot(*v) for v in expected) / (WHEEL_RADIUS * SPEED_LIMIT))
    aligned, _ = targets(twist, [0.0] * 4)
    angles, speeds = targets(twist, aligned)
    for angle, speed, (dx, dy) in zip(angles, speeds, expected, strict=True):
        assert abs(angle) <= STEER_LIMIT
        assert abs(speed) <= SPEED_LIMIT
        assert WHEEL_RADIUS * speed * math.cos(angle) == pytest.approx(dx / scale)
        assert WHEEL_RADIUS * speed * math.sin(angle) == pytest.approx(dy / scale)


def test_shortest_feasible_turn_and_drive_gate():
    twist = (0, 0.3, 0)
    angles, speeds = targets(twist, [1.0, -1.0, 1.0, -1.0])
    assert angles == pytest.approx([math.pi / 2, -math.pi / 2] * 2)
    assert speeds == [0] * 4
    aligned_rates = np.array([0.3, -0.3] * 2) / WHEEL_RADIUS
    np.testing.assert_allclose(targets(twist, angles)[1], aligned_rates)
    angles[0] -= 0.2
    np.testing.assert_allclose(targets(twist, angles)[1], aligned_rates / 2)
    assert targets((0, 0, 0), angles) == (angles, [0] * 4)
    assert targets((0.3, 0, 0), [2.0] * 4)[0] == [0] * 4


@pytest.fixture(scope="module")
def robot():
    config = ROOT / "config/controllers.yaml"
    doc = xacro.process_file(
        str(ROOT / "urdf/ranger.urdf.xacro"), mappings={"controllers": str(config)}
    )
    return ET.fromstring(doc.toxml())


def test_control_interfaces_and_geometry(robot):
    config = ROOT / "config/controllers.yaml"
    controllers = yaml.safe_load(config.read_text())
    assert robot.findtext("gazebo/plugin/parameters") == str(config)
    assert robot.findtext("ros2_control/hardware/plugin") == "gz_ros2_control/GazeboSimSystem"
    joints = {j.get("name"): j for j in robot.findall("ros2_control/joint")}
    assert set(joints) == set(STEERING + DRIVE)
    for controller, names, command, limit in [
        ("steering_controller", STEERING, "position", STEER_LIMIT),
        ("drive_controller", DRIVE, "velocity", SPEED_LIMIT),
    ]:
        assert controllers[controller]["ros__parameters"]["joints"] == names
        for name in names:
            (interface,) = joints[name].findall("command_interface")
            assert interface.get("name") == command
            assert float(interface.findtext("param[@name='min']")) == -limit
            assert float(interface.findtext("param[@name='max']")) == limit
            assert {i.get("name") for i in joints[name].findall("state_interface")} == {
                "position",
                "velocity",
            }
    for steer, drive, (x, y) in zip(STEERING, DRIVE, CORNERS, strict=True):
        axis = robot.find(f"joint[@name='{steer}']")
        xyz = list(map(float, axis.find("origin").get("xyz").split()))
        assert xyz[:2] == pytest.approx([x, y])
        assert axis.find("axis").get("xyz") == "0 0 1"
        wheel = robot.find(f"joint[@name='{drive}']")
        offset = list(map(float, wheel.find("origin").get("xyz").split()))
        assert offset == pytest.approx([0, 0, WHEEL_RADIUS - xyz[2]])
        assert wheel.find("axis").get("xyz") == "0 1 0"
        assert wheel.find("parent").get("link") == axis.find("child").get("link")
        link = wheel.find("child").get("link")
        cylinder = robot.find(f"link[@name='{link}']/collision/geometry/cylinder")
        assert float(cylinder.get("radius")) == WHEEL_RADIUS
    for body in robot.findall("link/inertial"):
        assert float(body.find("mass").get("value")) > 0
        assert all(float(body.find("inertia").get(i)) > 0 for i in ("ixx", "iyy", "izz"))


def test_official_visual_meshes(robot):
    # The split STL groups must preserve the original wheel size and all nine CAD links.
    used = set()
    for link in robot.findall("link"):
        name = link.get("name")
        if name == "laser":
            continue
        meshes = link.findall("visual/geometry/mesh")
        assert meshes, name
        for mesh in meshes:
            uri = mesh.get("filename")
            assert uri.startswith("package://ranger_gazebo/meshes/")
            path = ROOT / uri.removeprefix("package://ranger_gazebo/")
            assert path not in used
            used.add(path)
            data = path.read_bytes()
            count = int.from_bytes(data[80:84], "little")
            assert count > 0 and len(data) == 84 + 50 * count
            if path.name.endswith("_tire.stl"):
                triangles = np.frombuffer(data, dtype="3f4,(3,3)f4,u2", offset=84)
                radii = np.linalg.norm(triangles["f1"][:, :, 1:], axis=2)
                assert radii.max() == pytest.approx(WHEEL_RADIUS, abs=0.0001)
    assert used == set((ROOT / "meshes").glob("*.stl"))
    laser = robot.find("joint[@name='laser_joint']/origin").get("xyz")
    assert robot.findtext("gazebo/sensor/pose").startswith(laser + " ")
    assert float(laser.split()[2]) > 0.2168 + 0.2025  # Clear the top of the deck rails.


def test_map_matches_gazebo_collisions():
    lab = World(ROOT / "config/lab.yaml")
    rows, cols = np.indices(lab.blocked.shape)
    x = lab.x + (cols + 0.5) * lab.resolution
    y = lab.y + (rows + 0.5) * lab.resolution
    blocked = np.zeros_like(lab.blocked)
    scene = ET.parse(ROOT / "worlds/lab.sdf")
    for link in scene.findall("world/model/link"):
        if link.get("name") == "floor":
            continue
        cx, cy, _, roll, pitch, yaw = map(float, link.findtext("pose").split())
        assert roll == pitch == yaw == 0
        width, height, _ = map(float, link.findtext("collision/geometry/box/size").split())
        blocked |= (abs(x - cx) <= width / 2) & (abs(y - cy) <= height / 2)
    np.testing.assert_array_equal(lab.blocked, blocked)


def test_lab_coverage_profiles():
    from ranger_coverage.planner import Grid, plan

    lab = World(ROOT / "config/lab.yaml")
    # The ROS map server publishes resolution as float32.
    resolution = float(np.float32(lab.resolution))
    data = lab.blocked.astype(np.int8) * 100
    grid = Grid(resolution, (lab.x, lab.y, 0.0))
    result = plan(data, grid)
    assert (result.visited, result.skipped, result.revisits) == (122, 0, 21)
    assert result.length == pytest.approx(92.30)

    path = ROOT / "config/coverage_zone.yaml"
    params = yaml.safe_load(path.read_text())["coverage_planner"]["ros__parameters"]
    grid = Grid(
        resolution,
        grid.origin,
        params["spacing"],
        params["clearance"],
        bounds=tuple(params["bounds"]),
    )
    zone = plan(data, grid, (params["start_x"], params["start_y"]), fixed_yaw=params["fixed_yaw"])
    assert (zone.visited, zone.skipped, zone.revisits) == (12, 0, 0)
    assert zone.length == pytest.approx(7.15)
    assert all(yaw == 0 for _, _, yaw in zone.poses)
