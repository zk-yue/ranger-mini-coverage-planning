from glob import glob

from setuptools import setup

name = "ranger_gazebo"
setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml", "MODEL.md"]),
        *[
            ("share/" + name + "/" + directory, glob(directory + "/*.*"))
            for directory in ("config", "launch", "meshes", "urdf", "worlds", "scenes", "catalog")
        ],
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    maintainer="zk-yue",
    maintainer_email="zk-yue@users.noreply.github.com",
    description="Gazebo Fortress with ros2_control for a four-wheel steering base.",
    license="Apache-2.0 (code), BSD (AgileX CAD)",
    entry_points={
        "console_scripts": [
            "base_controller = ranger_gazebo.controller:main",
            "joy_control = ranger_gazebo.teleop:main",
            "lab_battery = ranger_gazebo.battery:main",
        ]
    },
)
