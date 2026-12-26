from setuptools import setup


package_name = "g1_nav_supervisor"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="G1 Nav maintainers",
    maintainer_email="maintainers@example.invalid",
    description="Nav2 mission supervision and read-only G1 preflight checks.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "g1_mission_supervisor = g1_nav_supervisor.g1_mission_supervisor:main",
            "g1_preflight_check = g1_nav_supervisor.g1_preflight_check:main",
        ],
    },
)
