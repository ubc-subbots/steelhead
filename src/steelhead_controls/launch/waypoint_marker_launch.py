from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Generate launch description for waypoint_marker."""
    ld = LaunchDescription()

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock",
    )

    waypoint_marker = Node(
        name="waypoint_marker",
        namespace="/steelhead/controls",
        package="steelhead_controls",
        executable="waypoint_marker",
        output="screen",
        parameters=[
            {
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                )
            }
        ],
    )

    ld.add_action(use_sim_time_arg)
    ld.add_action(waypoint_marker)

    return ld
