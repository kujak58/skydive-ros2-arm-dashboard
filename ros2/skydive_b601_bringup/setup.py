from glob import glob

from setuptools import find_packages, setup

package_name = "skydive_b601_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Hideki Shimobayashi",
    description="Start the B601-DM for the Skydive dashboard",
    license="Apache-2.0",
)
