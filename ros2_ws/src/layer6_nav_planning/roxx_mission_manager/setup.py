from setuptools import setup

package_name = "roxx_mission_manager"

setup(
    name=package_name,
    version="0.9.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/mission_manager.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ROXX Team",
    maintainer_email="roxx@nidar.local",
    description="Mission clock, phase machine and exit decision for the ROXX AirMouse.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_manager = roxx_mission_manager.mission_manager_node:main",
        ],
    },
)
