from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Generate launch description for the MS5837 depth driver and UKF pose adapter."""
    ld = LaunchDescription()

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock",
    )

    depth_publisher = Node(
        name="ms5837_depth_publisher",
        namespace="steelhead",
        package="steelhead_sensors",
        executable="ms5837_depth_publisher.py",
        output="screen",
        parameters=[
            {
                "port": "/dev/depth",
                "baud": 115200,
            }
        ],
    )

    depth_pose_publisher = Node(
        name="depth_pose_publisher",
        namespace="steelhead",
        package="steelhead_sensors",
        executable="depth_pose_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            }
        ],
    )

    ld.add_action(use_sim_time_arg)
    ld.add_action(depth_publisher)
    ld.add_action(depth_pose_publisher)

    return ld
