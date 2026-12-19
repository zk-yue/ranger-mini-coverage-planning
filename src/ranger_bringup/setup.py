from glob import glob

from setuptools import setup

package_name = "ranger_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        *[
            ("share/" + package_name + "/" + directory, glob(directory + "/" + pattern))
            for directory, pattern in [
                ("launch", "*.launch.py"),
                ("config", "*.yaml"),
                ("config", "*.lua"),
                ("states", "*.pbstream"),
                ("maps", "*.yaml"),
                ("maps", "*.pgm"),
                ("rviz", "*.rviz"),
            ]
        ],
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    maintainer="zk-yue",
    maintainer_email="zk-yue@users.noreply.github.com",
    description="Maps, visualization and ROS 2 launch files for Ranger Mini.",
    license="Apache-2.0",
)
