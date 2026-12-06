from setuptools import setup

package_name = "roxx_survivor_detector"

setup(
    name=package_name,
    version="0.9.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/survivor_detector.yaml"]),
        ("share/" + package_name + "/models", ["models/labels.txt", "models/README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ROXX Team",
    maintainer_email="roxx@nidar.local",
    description="YOLOv6n survivor detection + depth projection + 1 m grid tagging",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "survivor_detector_node = roxx_survivor_detector.survivor_detector_node:main",
            "survivor_map_reporter = roxx_survivor_detector.survivor_map_reporter_node:main",
        ],
    },
)
