from glob import glob
import os

from setuptools import find_packages, setup

package_name = "openmv_ae3_bridge"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    # viewer.html is loaded at runtime by viewer_server.py, so it has to ship
    # inside the Python package rather than only in share/.
    package_data={package_name: ["viewer.html"]},
    include_package_data=True,
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Aron",
    maintainer_email="aron@autodiscovery.co.uk",
    description="ROS 2 Jazzy bridge and browser viewer for OpenMV AE3 wrist cameras.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            f"bridge_node = {package_name}.bridge_node:main",
            f"viewer = {package_name}.viewer_server:main",
        ],
    },
)
