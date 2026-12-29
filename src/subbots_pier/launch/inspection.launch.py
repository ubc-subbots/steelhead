"""ROS 2 bring-up. Camera topic and output namespaces can be overridden at launch."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "image_topic": "/camera/image_raw",
        "transport": "raw",
        "ns": "pier",
        "publish_image": "false",
        "panel": "false",
    }
    declarations = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    node = Node(
        package="subbots_pier",
        executable="pier_node",
        namespace=LaunchConfiguration("ns"),
        output="screen",
        remappings=[("image", LaunchConfiguration("image_topic"))],
        parameters=[
            {
                "transport": ParameterValue(LaunchConfiguration("transport"), value_type=str),
                "publish_image": ParameterValue(
                    LaunchConfiguration("publish_image"), value_type=bool
                ),
                "panel": ParameterValue(LaunchConfiguration("panel"), value_type=bool),
            }
        ],
    )
    return LaunchDescription([*declarations, node])
