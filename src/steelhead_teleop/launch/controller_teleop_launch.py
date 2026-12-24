from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Generate launch description for joy translation and controller_teleop."""
    ld = LaunchDescription()

    launch_joy_arg = DeclareLaunchArgument(
        "launch_joy",
        default_value="true",
        description="Launch the ROS 2 joy driver node to publish standardized /joy",
    )

    joy_executable_arg = DeclareLaunchArgument(
        "joy_executable",
        default_value="game_controller_node",
        description="Executable in the joy package (game_controller_node or joy_node)",
    )

    device_id_arg = DeclareLaunchArgument(
        "device_id",
        default_value="0",
        description="SDL joystick device ID",
    )

    device_name_arg = DeclareLaunchArgument(
        "device_name",
        default_value="",
        description="Optional SDL joystick device name filter (empty uses device_id)",
    )

    joy_topic_arg = DeclareLaunchArgument(
        "joy_topic",
        default_value="/joy",
        description="Topic carrying standardized sensor_msgs/msg/Joy messages",
    )

    deadzone_arg = DeclareLaunchArgument(
        "deadzone",
        default_value="0.12",
        description="Symmetric stick deadzone in [0.0, 1.0)",
    )

    autorepeat_rate_arg = DeclareLaunchArgument(
        "autorepeat_rate",
        default_value="50.0",
        description="Rate (Hz) at which joy repeats messages to feed watchdogs",
    )

    trigger_mode_arg = DeclareLaunchArgument(
        "trigger_mode",
        default_value="zero_to_one",
        description=(
            "Trigger normalization mode: zero_to_one (game_controller_node) "
            "or one_to_neg_one (raw joy_node)"
        ),
    )

    initial_mode_arg = DeclareLaunchArgument(
        "initial_mode",
        default_value="assisted",
        description="Initial control mode (manual, assisted, auto, estop)",
    )

    manual_wrench_topic_arg = DeclareLaunchArgument(
        "manual_wrench_topic",
        default_value="/steelhead/controls/manual/input_forces",
        description="Topic used for raw wrench output when in MANUAL mode",
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock",
    )

    joy_node = Node(
        name="game_controller_node",
        namespace="/steelhead/teleop",
        package="joy",
        executable=LaunchConfiguration("joy_executable"),
        output="screen",
        parameters=[
            {
                "device_id": ParameterValue(
                    LaunchConfiguration("device_id"), value_type=int
                ),
                "device_name": ParameterValue(
                    LaunchConfiguration("device_name"), value_type=str
                ),
                "deadzone": ParameterValue(
                    LaunchConfiguration("deadzone"), value_type=float
                ),
                "autorepeat_rate": ParameterValue(
                    LaunchConfiguration("autorepeat_rate"), value_type=float
                ),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            }
        ],
        remappings=[("joy", LaunchConfiguration("joy_topic"))],
        condition=IfCondition(LaunchConfiguration("launch_joy")),
    )

    controller_teleop = Node(
        name="controller_teleop",
        namespace="/steelhead/teleop",
        package="steelhead_teleop",
        executable="controller_teleop",
        output="screen",
        parameters=[
            {
                "joy_topic": LaunchConfiguration("joy_topic"),
                "deadzone": ParameterValue(
                    LaunchConfiguration("deadzone"), value_type=float
                ),
                "trigger_mode": LaunchConfiguration("trigger_mode"),
                "initial_mode": LaunchConfiguration("initial_mode"),
                "manual_wrench_topic": LaunchConfiguration("manual_wrench_topic"),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            }
        ],
    )

    ld.add_action(launch_joy_arg)
    ld.add_action(joy_executable_arg)
    ld.add_action(device_id_arg)
    ld.add_action(device_name_arg)
    ld.add_action(joy_topic_arg)
    ld.add_action(deadzone_arg)
    ld.add_action(autorepeat_rate_arg)
    ld.add_action(trigger_mode_arg)
    ld.add_action(initial_mode_arg)
    ld.add_action(manual_wrench_topic_arg)
    ld.add_action(use_sim_time_arg)
    ld.add_action(joy_node)
    ld.add_action(controller_teleop)

    return ld
