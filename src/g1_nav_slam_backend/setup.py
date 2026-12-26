from setuptools import find_packages, setup

package_name = "g1_nav_slam_backend"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy", "scipy"],
    zip_safe=True,
    maintainer="G1 Nav maintainers",
    maintainer_email="maintainers@example.invalid",
    description="Scan Context loop closure and robust planar pose graph optimization for FAST-LIO2.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "g1_pgo_node = g1_nav_slam_backend.g1_pgo_node:main",
            "g1_offline_pgo = g1_nav_slam_backend.g1_offline_pgo:main",
        ],
    },
)
