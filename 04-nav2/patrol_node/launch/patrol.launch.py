"""Launch the patrol node with configs installed inside the patrol_node package."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("patrol_node")
    config_dir = os.path.join(package_share, "config")

    default_params_file = os.path.join(config_dir, "patrol_node.yaml")
    default_points_file = os.path.join(config_dir, "patrol_points.yaml")

    params_file = LaunchConfiguration("params_file")
    points_file = LaunchConfiguration("points_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    on_failure = LaunchConfiguration("on_failure")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params_file,
                description="巡逻节点参数文件",
            ),
            DeclareLaunchArgument(
                "points_file",
                default_value=default_points_file,
                description="巡逻点位 YAML 文件",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="是否使用 Gazebo 仿真时间",
            ),
            DeclareLaunchArgument(
                "on_failure",
                default_value="skip",
                description="失败策略：skip 或 stop",
            ),
            Node(
                package="patrol_node",
                executable="patrol_node",
                name="patrol_node",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "points_file": points_file,
                        "use_sim_time": ParameterValue(
                            use_sim_time, value_type=bool
                        ),
                        "on_failure": on_failure,
                    },
                ],
            ),
        ]
    )
