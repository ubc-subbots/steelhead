import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Generate launch description for the UKF state estimator."""
    ld = LaunchDescription()

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock",
    )

    config = os.path.join(
        get_package_share_directory("steelhead_localization"),
        "config",
        "state_estimator_config.yaml",
    )

    state_estimator = Node(
        name="state_estimator",
        namespace="/steelhead/controls/ukf",
        package="robot_localization",
        executable="ukf_node",
        output="screen",
        parameters=[
            config,
            {
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                )
            },
        ],
    )

    ld.add_action(use_sim_time_arg)
    ld.add_action(state_estimator)

    return ld
