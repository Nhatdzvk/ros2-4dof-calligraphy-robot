from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = "robo_artist_ros2"
    share = Path(get_package_share_directory(pkg))
    defaults = dict(
        source="bundle",
        bundle="calligraphy_tam",
        text="Tâm",
        image="",
        paper="flat_0deg",
        speed="1",
        rviz="true",
        viewer="false",
        output_dir="",
    )
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    scene = {
        k: ParameterValue(LaunchConfiguration(k), value_type=str)
        for k in ("source", "bundle", "text", "image", "paper")
    }
    sim = {
        **scene,
        "speed": ParameterValue(LaunchConfiguration("speed"), value_type=int),
        "viewer": ParameterValue(LaunchConfiguration("viewer"), value_type=bool),
        "output_dir": ParameterValue(LaunchConfiguration("output_dir"), value_type=str),
    }
    description = (share / "urdf/arm_4dof_calligraphy.urdf").read_text(encoding="utf-8")
    return LaunchDescription(
        args
        + [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": description, "use_sim_time": True}],
            ),
            Node(
                package=pkg,
                executable="mujoco_sim_node",
                parameters=[sim],
                output="screen",
            ),
            Node(
                package=pkg,
                executable="planner_node",
                parameters=[scene],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                condition=IfCondition(LaunchConfiguration("rviz")),
                arguments=["-d", str(share / "rviz/calligraphy_studio.rviz")],
                parameters=[{"use_sim_time": True}],
            ),
        ]
    )
