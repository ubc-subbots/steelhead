from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    ld = LaunchDescription()

    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="steelhead",
        description=(
            "Robot directory name under steelhead_controls/robots (e.g. steelhead, piranha, cube)"
        ),
    )

    config = PathJoinSubstitution(
        [
            FindPackageShare("steelhead_controls"),
            "robots",
            LaunchConfiguration("robot"),
            "thruster_config.yaml",
        ]
    )

    thrust_allocator = Node(
        name="thrust_allocator",
        namespace="/steelhead/controls",
        package="steelhead_controls",
        executable="thrust_allocator",
        output="screen",
        parameters=[config],
        remappings=[("/steelhead/controls/signals", "/motor_control")],
    )

    ld.add_action(robot_arg)
    ld.add_action(thrust_allocator)

    return ld
