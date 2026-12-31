import os
from glob import glob

from setuptools import setup

package_name = "steelhead_uwr"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name, package_name + ".tasks"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="logan",
    maintainer_email="logan.fillo@gmail.com",
    description="Autonomous runs for the EDGE Underwater Robotics Challenge",
    license="TODO: License declaration",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "autonomy = steelhead_uwr.autonomy:main",
            "keyboard_drive = steelhead_uwr.keyboard_drive:main",
        ],
    },
)
