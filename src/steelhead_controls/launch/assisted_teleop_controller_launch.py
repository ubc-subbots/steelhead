from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Generate launch description for assisted_teleop_controller."""
    ld = LaunchDescription()

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock",
    )

    use_ukf_velocity_fallback_arg = DeclareLaunchArgument(
        "use_ukf_velocity_fallback",
        default_value="false",
        description=(
            "Use UKF twist when direct DVL reports are absent (for Gazebo simulation)"
        ),
    )

    assisted_controller = Node(
        name="assisted_teleop_controller",
        namespace="/steelhead",
        package="steelhead_controls",
        executable="assisted_teleop_controller",
        output="screen",
        parameters=[
            {
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
                "use_ukf_velocity_fallback": ParameterValue(
                    LaunchConfiguration("use_ukf_velocity_fallback"), value_type=bool
                ),
            }
        ],
    )

    ld.add_action(use_sim_time_arg)
    ld.add_action(use_ukf_velocity_fallback_arg)
    ld.add_action(assisted_controller)

    return ld
