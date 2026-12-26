from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Generate launch description for the control_mux wrench arbiter."""
    ld = LaunchDescription()

    initial_mode_arg = DeclareLaunchArgument(
        "initial_mode",
        default_value="1",
        description="Initial ControlMode (0=MANUAL, 1=ASSISTED, 2=AUTO, 3=ESTOP)",
    )

    command_timeout_arg = DeclareLaunchArgument(
        "command_timeout_sec",
        default_value="0.5",
        description="Seconds before zeroing output when active command source stalls",
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock",
    )

    control_mux = Node(
        name="control_mux",
        namespace="/steelhead/controls",
        package="steelhead_controls",
        executable="control_mux",
        output="screen",
        parameters=[
            {
                "initial_mode": ParameterValue(
                    LaunchConfiguration("initial_mode"), value_type=int
                ),
                "command_timeout_sec": ParameterValue(
                    LaunchConfiguration("command_timeout_sec"), value_type=float
                ),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            }
        ],
    )

    ld.add_action(initial_mode_arg)
    ld.add_action(command_timeout_arg)
    ld.add_action(use_sim_time_arg)
    ld.add_action(control_mux)

    return ld
