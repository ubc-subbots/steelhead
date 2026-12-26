from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for the unified pid_controller node."""
    ld = LaunchDescription()

    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")

    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="steelhead",
        description=(
            "Robot directory name under steelhead_controls/robots "
            "(e.g. steelhead, piranha, cube)"
        ),
    )

    use_control_mode_arg = DeclareLaunchArgument(
        "use_control_mode",
        default_value="false",
        description=(
            "Gate inputs using /steelhead/controls/active_mode for shared "
            "assisted/autonomous control"
        ),
    )

    output_forces_topic_arg = DeclareLaunchArgument(
        "output_forces_topic",
        default_value="/steelhead/controls/input_forces",
        description="Output Wrench topic for PID commands",
    )

    config = PathJoinSubstitution(
        [
            FindPackageShare("steelhead_controls"),
            "robots",
            LaunchConfiguration("robot"),
            "pid_config.yaml",
        ]
    )

    steelhead_pid_controller = Node(
        package="steelhead_controls",
        namespace="/steelhead/controls",
        executable="pid_controller",
        name="pid_controller",
        output="screen",
        parameters=[
            config,
            {
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
                "use_control_mode": ParameterValue(
                    LaunchConfiguration("use_control_mode"), value_type=bool
                ),
                "output_forces_topic": LaunchConfiguration("output_forces_topic"),
            },
        ],
    )

    ld.add_action(robot_arg)
    ld.add_action(use_sim_time_arg)
    ld.add_action(use_control_mode_arg)
    ld.add_action(output_forces_topic_arg)
    ld.add_action(steelhead_pid_controller)

    return ld
