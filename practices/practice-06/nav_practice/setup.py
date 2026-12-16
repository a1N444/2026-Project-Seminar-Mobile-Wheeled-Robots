from glob import glob

from setuptools import setup

package = "nav_practice"
folders = (
    "behavior_trees",
    "config",
    "launch",
    "maps",
    "protos",
    "rviz",
    "urdf",
    "worlds",
)
files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package]),
    ("share/" + package, ["package.xml", "LICENSE"]),
]
for folder in folders:
    files.append((f"share/{package}/{folder}", glob(f"{folder}/*.*")))

setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=files,
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            "drive = nav_practice.drive:main",
            "series = nav_practice.series:main",
            "plot = nav_practice.plot:main",
        ]
    },
)
