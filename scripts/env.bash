# Source from Bash before building, and again after building.
_ranger_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -z "${ROS_DISTRO:-}" ]] || ! command -v ros2 >/dev/null; then
    if [[ -f "$_ranger_root/.ros-local.bash" ]]; then
        source "$_ranger_root/.ros-local.bash" || return 1
    elif [[ -f /opt/ros/humble/setup.bash ]]; then
        source /opt/ros/humble/setup.bash || return 1
    fi
fi
if [[ "${ROS_DISTRO:-}" != humble ]] || ! command -v ros2 >/dev/null || ! command -v colcon >/dev/null; then
    echo "Activate ROS 2 Humble and install colcon first." >&2
    return 1
fi
if [[ -f "$_ranger_root/install/local_setup.bash" ]]; then
    source "$_ranger_root/install/local_setup.bash"
fi
unset _ranger_root
