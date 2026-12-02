from glob import glob

from setuptools import setup

package = "slam_practice"

setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml", "LICENSE"]),
        *[
            ("share/" + package + "/" + folder, glob(folder + "/*"))
            for folder in (
                "config",
                "launch",
                "maps",
                "protos",
                "rviz",
                "urdf",
                "worlds",
            )
        ],
    ],
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": ["circle_motion = slam_practice.circle_motion:main"]
    },
)
