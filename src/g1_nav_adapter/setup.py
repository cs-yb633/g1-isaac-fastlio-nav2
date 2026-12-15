from setuptools import find_packages, setup


package_name = "g1_nav_adapter"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="G1 Nav maintainers",
    maintainer_email="maintainers@example.invalid",
    description="Real-robot odometry, scan filtering, and LiDAR diagnostics for Unitree G1 navigation.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "g1_odom_tf_node = g1_nav_adapter.g1_odom_tf_node:main",
            "g1_scan_filter = g1_nav_adapter.g1_scan_filter:main",
            "g1_lidar_check = g1_nav_adapter.g1_lidar_check:main",
            "dog_odom_probe = g1_nav_adapter.dog_odom_probe:main",
            "dog_odom_analyze = g1_nav_adapter.odom_analysis:main",
        ],
    },
)
