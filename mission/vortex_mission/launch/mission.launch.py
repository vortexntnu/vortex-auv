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
            DeclareLaunchArgument(
                "tree", default_value="", description="behaviour tree, see trees/"
            ),
            DeclareLaunchArgument(
                "course",
                default_value="ahead",
                description="where the course is at the start: ahead, left, right or behind",
            ),
            DeclareLaunchArgument(
                "save", default_value="", description="write what was seen as a premap"
            ),
            Node(
                package="vortex_mission",
                executable="mission",
                name="mission",
                namespace=LaunchConfiguration("namespace"),
                arguments=[
                    "--config",
                    LaunchConfiguration("config"),
                    "--map",
                    LaunchConfiguration("map"),
                    "--tree",
                    LaunchConfiguration("tree"),
                    "--course",
                    LaunchConfiguration("course"),
                    "--save",
                    LaunchConfiguration("save"),
                ],
                output="screen",
            ),
        ]
    )
