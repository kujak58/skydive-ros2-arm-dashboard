from glob import glob

from setuptools import find_packages, setup

package_name = "skydive_b601_dashboard"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/web", glob("web/*.*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Hideki Shimobayashi",
    description="Skydive dashboard for the B601-DM",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "camera_manager = skydive_b601_dashboard.camera_manager:main",
            "jog_node = skydive_b601_dashboard.jog_node:main",
            "sim_camera_node = skydive_b601_dashboard.sim_camera_node:main",
            "web_server = skydive_b601_dashboard.web_server:main",
        ],
    },
)
