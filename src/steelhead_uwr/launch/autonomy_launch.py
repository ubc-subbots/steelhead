from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


# Launch the autonomy node.
def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare("steelhead_uwr"), "config"])
    sim_time = {
        "use_sim_time": ParameterValue(
            LaunchConfiguration("use_sim_time"), value_type=bool
        )
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the simulation clock",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value=PathJoinSubstitution([config, "autonomy.yaml"]),
                description="Path to the pool, prop and colour settings",
            ),
            DeclareLaunchArgument(
                "sensors_file",
                default_value=PathJoinSubstitution([config, "sensors_robot.yaml"]),
                description="Path to the camera and DVL settings",
            ),
            Node(
                package="steelhead_uwr",
                executable="autonomy",
                output="screen",
                parameters=[
                    LaunchConfiguration("config_file"),
                    LaunchConfiguration("sensors_file"),
                    sim_time,
                ],
            ),
        ]
    )
