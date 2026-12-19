import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from auv_setup.launch_arg_common import (
    declare_drone_and_namespace_args,
    resolve_drone_and_namespace,
)


def launch_setup(context, *args, **kwargs):
    """Set up the topside nodes with drone-specific namespace."""
    drone, namespace = resolve_drone_and_namespace(context)
    orientation_mode = LaunchConfiguration("orientation_mode").perform(context)
    controller = LaunchConfiguration("controller").perform(context)

    if controller == "flightstick":
        interface_package = "flightstick_interface_auv"
        joy_deadzone = 0.0
    else:
        interface_package = "joystick_interface_auv"
        joy_deadzone = 0.15

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joystick_driver",
        namespace=namespace,
        output="screen",
        parameters=[
            {"deadzone": joy_deadzone},
            {"autorepeat_rate": 100.0},
        ],
    )

    joystick_interface_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(interface_package),
                "launch",
                f"{interface_package}.launch.py",
            )
        ),
        launch_arguments={
            "drone": drone,
            "orientation_mode": orientation_mode,
            "namespace": namespace,
        }.items(),
    )

    return [joy_node, joystick_interface_launch]


def generate_launch_description() -> LaunchDescription:
    """Generate the launch description for the topside AUV setup.

    This function sets up the environment variable for ROS console formatting,
    initializes the joystick node with specific parameters and remappings, and
    includes the joystick interface launch description.

    Returns:
        LaunchDescription: The launch description containing the environment
        variable setting, joystick node, and joystick interface launch.

    """
    set_env_var = SetEnvironmentVariable(
        name="ROSCONSOLE_FORMAT", value="[${severity}] [${time}] [${node}]: ${message}"
    )

    return LaunchDescription(
        [set_env_var]
        + declare_drone_and_namespace_args()
        + [
            DeclareLaunchArgument(
                "orientation_mode",
                default_value="euler",
                description="Reference orientation representation: 'euler' (ReferenceFilter) or 'quat' (ReferenceFilterQuat)",
                choices=["euler", "quat"],
            ),
            DeclareLaunchArgument(
                "controller",
                default_value="xbox",
                description="Topside controller: 'xbox' (joystick_interface_auv) or 'flightstick' (flightstick_interface_auv, Logitech Extreme 3D Pro)",
                choices=["xbox", "flightstick"],
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
