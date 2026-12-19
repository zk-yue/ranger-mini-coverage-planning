# Contributing to Coverage Path Planning

Build the workspace on Ubuntu 22.04 with ROS 2 Humble using the [quick start](README.md#quick-start). Before submitting a change, use Ruff 0.11.12 and run the same checks as [CI](.github/workflows/ros2.yml).

```bash
source scripts/env.bash
ruff format --check src scripts
ruff check src scripts
colcon build
source install/local_setup.bash
colcon test --python-testing pytest --return-code-on-test-failure
colcon test-result --verbose
python3 scripts/smoke_test.py
```

For planner changes, verify reachable samples, route length, revisits and the bounded mission using the [coverage demo guide](scripts/demos/README.md#coverage-planning-and-execution).

Changes to the Gazebo model or controllers also need an isolated Fortress run. Follow the [Gazebo recording guide](scripts/demos/README.md#gazebo-fortress) to check the wheel feedback, command timeout and Nav2 goals. CI checks the Xacro, controller interfaces, kinematics and lab map without starting the graphics engine.

## Making changes

- Keep [grid planning](src/ranger_coverage/ranger_coverage/planner.py) independent of ROS, file formats and GUI libraries. Include map resolution, origin, obstacles, start pose and expected behavior in regression cases.
- When changing chassis dimensions, check the kinematic model, URDF, Nav2 footprint and planner clearance together. Verify duplicate requests, cancellation and rejection in an isolated simulation domain before testing on hardware.
- Declare runtime dependencies in the relevant `package.xml`. Keep assets portable and exclude build outputs, bags, credentials, caches and local environment files.
- Update the [English](README.md) and [Chinese](README.zh-CN.md) guides together. The [demo guide](scripts/demos/README.md) explains how to refresh the shared GIFs.
- Verify redistribution rights for maps, models and upstream code before adding them. Record sources and licensing terms in [NOTICE](NOTICE). New code uses Apache-2.0.

## Reporting issues and opening pull requests

Include reproducible commands, the ROS distribution, relevant node logs and expected behavior in bug reports. For a pull request, describe the motivation, changes to topics or parameters, test results and hardware conditions that still need validation.
