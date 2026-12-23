from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("namespace", default_value="nautilus"),
            DeclareLaunchArgument("config", description="mission file"),
            DeclareLaunchArgument("map", description="premap.yaml"),
            Node(
                package="vortex_autonomy",
                executable="autonomy",
                name="autonomy",
                namespace=LaunchConfiguration("namespace"),
                arguments=[
                    "--config",
                    LaunchConfiguration("config"),
                    "--map",
                    LaunchConfiguration("map"),
                ],
                output="screen",
            ),
        ]
    )
