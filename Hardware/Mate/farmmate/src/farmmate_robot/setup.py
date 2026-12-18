from glob import glob
from setuptools import find_packages, setup

setup(
    name="farmmate_robot",
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/farmmate_robot"]),
        ("share/farmmate_robot", ["package.xml"]),
        ("share/farmmate_robot/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["report_node = farmmate_robot.bundle_node:main", "bundle_node = farmmate_robot.bundle_node:main",
                                      "battery_node = farmmate_robot.battery_node:main",
                                      "lcd_status_node = farmmate_robot.lcd_status_node:main"]},
)
