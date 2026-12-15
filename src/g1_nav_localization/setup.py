from setuptools import find_packages, setup

package_name = "g1_nav_localization"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy", "PyYAML"],
    zip_safe=True,
    maintainer="G1 Nav maintainers",
    maintainer_email="maintainers@example.invalid",
    description="FAST-LIO2 bridge, 3D ICP localizer, STVL ground filter, and PCD-to-Nav2 mapper for Unitree G1.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "g1_fastlio_odom_bridge = g1_nav_localization.g1_fastlio_odom_bridge:main",
            "g1_3d_localizer = g1_nav_localization.g1_3d_localizer:main",
            "g1_pointcloud_ground_filter = g1_nav_localization.g1_pointcloud_ground_filter:main",
            "g1_pcd_to_nav2_map = g1_nav_localization.g1_pcd_to_nav2_map:main",
        ],
    },
)
