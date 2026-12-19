from setuptools import setup

package_name = "ranger_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/urdf", ["urdf/ranger.urdf"]),
    ],
    install_requires=["setuptools", "numpy", "PyYAML"],
    extras_require={"test": ["pytest"]},
    zip_safe=False,
    maintainer="zk-yue",
    maintainer_email="zk-yue@users.noreply.github.com",
    description="Planar four-wheel steering simulator with odometry and laser scans.",
    license="Apache-2.0",
    entry_points={"console_scripts": ["planar_sim = ranger_sim.node:main"]},
)
