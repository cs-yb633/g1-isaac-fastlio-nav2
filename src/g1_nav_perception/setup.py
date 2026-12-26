from glob import glob

from setuptools import setup

package_name = "g1_nav_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy", "scipy"],
    zip_safe=True,
    maintainer="G1 Nav maintainers",
    maintainer_email="maintainers@example.invalid",
    description="D435 ground segmentation and near-field obstacle fusion for Unitree G1.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "g1_d435_obstacle_node = g1_nav_perception.g1_d435_obstacle_node:main",
            "g1_sensor_fusion_node = g1_nav_perception.g1_sensor_fusion_node:main",
        ],
    },
)
