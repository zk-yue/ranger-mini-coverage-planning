from glob import glob

from setuptools import setup

package_name = "ranger_coverage"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/ranger_coverage/history", glob("history/*.json")),
    ],
    install_requires=["setuptools", "numpy"],
    extras_require={"test": ["pytest"]},
    zip_safe=False,
    maintainer="zk-yue",
    maintainer_email="zk-yue@users.noreply.github.com",
    description="Plan reachable coverage paths and dispatch them to Nav2.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "coverage_planner = ranger_coverage.node:main",
            "replay_history = ranger_coverage.history:main",
        ]
    },
)
