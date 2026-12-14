from os.path import relpath
from pathlib import Path
from setuptools import setup

name = "robo_artist_ros2"
here = Path(__file__).resolve().parent
repo = here.parents[2]
share = "share/" + name

resources = [
    ("share/ament_index/resource_index/packages", ["resource/" + name]),
    (share, ["package.xml"]),
]

for directory in (
    "launch",
    "rviz",
    "configs",
    "assets/meshes",
    "assets/urdf",
):
    base = here if directory in ("launch", "rviz") else repo
    sources = [
        relpath(p, here) for p in sorted((base / directory).glob("*")) if p.is_file()
    ]
    if not sources:
        raise FileNotFoundError(f"Missing package resources in {base / directory}")
    resources.append((share + "/" + Path(directory).name, sources))

setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=resources,
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=False,
    entry_points={
        "console_scripts": [
            "joint_demo_node = robo_artist_ros2.joint_demo_node:main",
        ]
    },
)
