"""Start the integrated 4R simulation. Use viewer:=false rviz:=false for CI."""

from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = "robo_artist_ros2"
    share = Path(get_package_share_directory(pkg))
    args = {
        "viewer": "true",
        "rviz": "true",
        "record": "false",
        "speed": "1.0",
        "python": str(Path.home() / "mujoco-env/bin/python"),
        "output_dir": str(Path.cwd() / "outputs/ros2"),
    }
    launch = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    cfg = LaunchConfiguration
    bridge = Node(
        package=pkg,
        executable="mujoco_bridge_node",
        prefix=[cfg("python")],
        parameters=[
            {
                "viewer": ParameterValue(cfg("viewer"), value_type=bool),
                "speed": ParameterValue(cfg("speed"), value_type=float),
                "output_dir": ParameterValue(cfg("output_dir"), value_type=str),
            }
        ],
        output="screen",
    )
    launch.extend(
        [
            RegisterEventHandler(
                OnProcessExit(
                    target_action=bridge, on_exit=[Shutdown(reason="MuJoCo bridge exited")]
                )
            ),
            bridge,
            Node(package=pkg, executable="planner_node", prefix=[cfg("python")], output="screen"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {
                        "robot_description": (share / "urdf/arm_4dof_calligraphy.urdf").read_text(),
                        "use_sim_time": True,
                        "publish_frequency": 100.0,
                    }
                ],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                condition=IfCondition(cfg("rviz")),
                parameters=[{"use_sim_time": True}],
                arguments=["-d", str(share / "rviz/calligraphy.rviz")],
            ),
            ExecuteProcess(
                condition=IfCondition(cfg("record")),
                output="screen",
                cmd=[
                    "ros2",
                    "bag",
                    "record",
                    "-o",
                    PathJoinSubstitution(
                        [cfg("output_dir"), datetime.now().strftime("bag_%Y%m%d_%H%M%S_%f")]
                    ),
                    "/clock",
                    "/joint_states",
                    "/brush_pose",
                    "/brush_force",
                    "/tf",
                    "/tf_static",
                    "/robot_description",
                    "/desired_path",
                    "/run_summary",
                    "/paper_marker",
                    "/tcp_trail",
                    "/ink",
                    "/planned_strokes",
                    "/pen_up_path",
                    "/force_marker",
                ],
            ),
        ]
    )
    return LaunchDescription(launch)
