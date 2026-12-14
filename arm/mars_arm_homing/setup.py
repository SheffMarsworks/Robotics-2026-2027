from glob import glob

from setuptools import setup

package_name = "mars_arm_homing"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MARS team",
    maintainer_email="todo@example.com",
    description="Homing for the MARS arm: ODrive limit switches, CubeMars hardstops.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "arm_homing = mars_arm_homing.homing_node:main",
        ],
    },
)
