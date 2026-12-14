"""Launch Stage 1 4-DOF Cobot URDF + CAD STL meshes in RViz2.

Modes:
  - `mode:=gui` (default): Opens `joint_state_publisher_gui` sliders + `RViz2`.
  - `mode:=demo`: Runs smooth continuous 4-DOF kinematic sweep (`joint_demo_node`) + TCP trail in `RViz2`.
  - `mode:=headless`: Runs `joint_state_publisher` without GUI window (for automated tests).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg = "robo_artist_ros2"
    share = Path(get_package_share_directory(pkg))
    urdf_text = (share / "urdf" / "arm_4dof_calligraphy.urdf").read_text(encoding="utf-8")
    rviz_cfg = str(share / "rviz" / "urdf_rviz2.rviz")

    home_zeros = {
        "zeros.joint_1": 0.0,
        "zeros.joint_2": 0.7853981633974483,
        "zeros.joint_3": -1.5707963267948966,
        "zeros.joint_4": -0.7853981633974483,
    }

    mode = LaunchConfiguration("mode")
    rviz = LaunchConfiguration("rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="gui",
                description="Joint driver mode: 'gui' (sliders), 'demo' (smooth sweep), or 'headless'",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Launch RViz2 window ('true' or 'false')",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": urdf_text}],
            ),
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                output="screen",
                parameters=[home_zeros],
                condition=IfCondition(PythonExpression(["'", mode, "' == 'gui'"])),
            ),
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                output="screen",
                parameters=[home_zeros],
                condition=IfCondition(PythonExpression(["'", mode, "' == 'headless'"])),
            ),
            Node(
                package=pkg,
                executable="joint_demo_node",
                output="screen",
                condition=IfCondition(PythonExpression(["'", mode, "' == 'demo'"])),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                output="screen",
                arguments=["-d", rviz_cfg],
                condition=IfCondition(rviz),
            ),
        ]
    )
