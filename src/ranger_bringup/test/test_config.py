from pathlib import Path

import yaml

ROOT = Path(__file__).parents[1]


def test_portable_maps():
    for name in ("mymap", "mymap_large"):
        metadata = yaml.safe_load((ROOT / f"maps/{name}.yaml").read_text())
        assert metadata["image"] == f"{name}.pgm"
        assert (ROOT / "maps" / metadata["image"]).is_file()


def test_holonomic_configuration():
    nav = yaml.safe_load((ROOT / "config/nav2.yaml").read_text())
    cover = yaml.safe_load((ROOT / "config/coverage.yaml").read_text())
    assert nav["amcl"]["ros__parameters"]["robot_model_type"] == "nav2_amcl::OmniMotionModel"
    assert nav["slam_toolbox"]["ros__parameters"]["base_frame"] == "base_link"
    assert nav["waypoint_follower"]["ros__parameters"]["stop_on_failure"]
    dwb = nav["controller_server"]["ros__parameters"]["FollowPath"]
    smoother = nav["velocity_smoother"]["ros__parameters"]
    assert smoother["min_velocity"][1] <= dwb["min_vel_y"] < 0
    assert smoother["max_velocity"][1] >= dwb["max_vel_y"] > 0
    for costmap in ("local_costmap", "global_costmap"):
        radius = nav[costmap][costmap]["ros__parameters"]["robot_radius"]
        assert cover["coverage_planner"]["ros__parameters"]["clearance"] >= radius


def test_preserved_maps_and_states():
    maps = ROOT / "maps"
    files = list(maps.glob("*.yaml"))
    assert len(files) == 9
    for file in files:
        metadata = yaml.safe_load(file.read_text())
        assert metadata["image"] == file.with_suffix(".pgm").name
        with file.with_suffix(".pgm").open("rb") as f:
            assert f.readline().strip() == b"P5"
    states = list((ROOT / "states").glob("*.pbstream"))
    assert {f.stem for f in states} == {"mymap", "mymap_large", "mymap1"}
    assert all(f.stat().st_size > 1_000_000 for f in states)
