from glob import glob

from setuptools import find_packages, setup

package_name = "skydive_b601_driver"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Hideki Shimobayashi",
    description="ROS 2 driver for the Seeed reBot Arm B601-DM with its stock gripper",
    license="Apache-2.0",
    entry_points={
        "console_scripts": ["arm_node = skydive_b601_driver.arm_node:main"],
    },
)
