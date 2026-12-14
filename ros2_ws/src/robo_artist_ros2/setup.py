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
    sources = [relpath(p, here) for p in sorted((base / directory).glob("*")) if p.is_file()]
    if not sources:
        raise FileNotFoundError(f"Missing package resources in {base / directory}")
    resources.append((share + "/" + Path(directory).name, sources))

# Mirror the standalone directory layout for the MuJoCo model and SVG samples.
for folder in ("assets/meshes", "assets/mjcf", "assets/calligraphy"):
    resources.append(
        (
            share + "/" + folder,
            [relpath(p, here) for p in sorted((repo / folder).iterdir()) if p.is_file()],
        )
    )
resources.append(
    (
        share + "/scripts",
        [
            relpath(repo / "scripts" / (name + ".py"), here)
            for name in ("kinematics", "trajectory", "brush_demo", "geometry_demo", "calligraphy")
        ],
    )
)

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
            "mujoco_bridge_node = robo_artist_ros2.mujoco_bridge_node:main",
            "planner_node = robo_artist_ros2.planner_node:main",
            "write_word = robo_artist_ros2.write_word:main",
            "joint_demo_node = robo_artist_ros2.joint_demo_node:main",
        ]
    },
)
