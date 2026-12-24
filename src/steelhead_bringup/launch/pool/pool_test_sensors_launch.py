import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    ld = LaunchDescription()

    use_dvl_arg = DeclareLaunchArgument(
        "use_dvl",
        default_value="true",
        description="Launch the Water Linked DVL driver and twist adapter",
    )

    imu = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_sensors"),
                "launch",
                "imu_publisher_launch.py",
            )
        )
    )

    cameras = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_sensors"),
                "launch",
                "cameras_publisher_launch.py",
            )
        )
    )

    actuators_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("steelhead_controls")
            + "/launch/actuators_command_server_launch.py"
        )
    )

    depth_sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory("steelhead_sensors")
            + "/launch/depth_sensor_publisher_launch.py"
        )
    )

    dvl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_sensors"),
                "launch",
                "dvl_publisher_launch.py",
            )
        ),
        condition=IfCondition(LaunchConfiguration("use_dvl")),
    )

    bag_record = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_bringup"),
                "launch",
                "bag_record_launch.py",
            )
        )
    )

    state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "state_publisher_launch.py",
            )
        ),
        launch_arguments={"use_sim_time": "false"}.items(),
    )

    ld.add_action(use_dvl_arg)
    ld.add_action(bag_record)
    ld.add_action(state_publisher)
    ld.add_action(imu)
    ld.add_action(cameras)
    ld.add_action(actuators_server)
    ld.add_action(depth_sensor)
    ld.add_action(dvl)

    return ld
