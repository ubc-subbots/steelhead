import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    """Generate launch description for running a BehaviorTree mission in the pool."""
    ld = LaunchDescription()

    mission_arg = DeclareLaunchArgument(
        "mission",
        default_value="prequalification.xml",
        description="Behavior tree XML file in steelhead_mission/missions or absolute path",
    )

    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="piranha",
        description=(
            "Robot directory name under steelhead_controls/robots (e.g. piranha, steelhead, cube)"
        ),
    )

    mission_delay_arg = DeclareLaunchArgument(
        "mission_delay",
        default_value="5.0",
        description=(
            "Seconds to wait before starting mission_runner"
        ),
    )

    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="true",
        description="Record all topics to a rosbag under ~/pool_test_bags",
    )

    use_dvl_arg = DeclareLaunchArgument(
        "use_dvl",
        default_value="true",
        description="Launch the Water Linked DVL driver and twist adapter",
    )

    bag_record = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_bringup"),
                "launch",
                "bag_record_launch.py",
            )
        ),
        condition=IfCondition(LaunchConfiguration("record_bag")),
    )

    state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "state_publisher_launch.py",
            )
        ),
        launch_arguments={
            "robot": LaunchConfiguration("robot"),
            "use_sim_time": "false",
        }.items(),
    )

    serial = ComposableNodeContainer(
        name="serial_subscriber_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package="steelhead_sensors",
                plugin="steelhead_sensors::SerialSubscriber",
                name="serial_subscriber",
            ),
        ],
        output="both",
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

    pressure_sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_sensors"),
                "launch",
                "depth_sensor_publisher_launch.py",
            )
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
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "actuators_command_server_launch.py",
            )
        )
    )

    thrust_allocator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "thrust_allocator_launch.py",
            )
        ),
        launch_arguments={"robot": LaunchConfiguration("robot")}.items(),
    )

    pid_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "pid_controller_launch.py",
            )
        ),
        launch_arguments={
            "robot": LaunchConfiguration("robot"),
            "use_sim_time": "false",
        }.items(),
    )

    state_estimator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_localization"),
                "launch",
                "state_estimator_launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": "false",
            "config_file": "pool_state_estimator_config.yaml",
        }.items(),
    )

    waypoint_marker = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "waypoint_marker_launch.py",
            )
        ),
        launch_arguments={"use_sim_time": "false"}.items(),
    )

    yolo_detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_vision"),
                "launch",
                "yolo_detector_launch.py",
            )
        )
    )

    mission_runner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_mission"),
                "launch",
                "mission_runner_launch.py",
            )
        ),
        launch_arguments={
            "mission": LaunchConfiguration("mission"),
            "use_sim_time": "false",
        }.items(),
    )

    delayed_mission = TimerAction(
        period=LaunchConfiguration("mission_delay"),
        actions=[mission_runner],
    )

    ld.add_action(mission_arg)
    ld.add_action(robot_arg)
    ld.add_action(mission_delay_arg)
    ld.add_action(record_bag_arg)
    ld.add_action(use_dvl_arg)
    ld.add_action(bag_record)
    ld.add_action(state_publisher)
    ld.add_action(serial)
    ld.add_action(imu)
    ld.add_action(pressure_sensor)
    ld.add_action(dvl)
    ld.add_action(cameras)
    ld.add_action(actuators_server)
    ld.add_action(thrust_allocator)
    ld.add_action(pid_controller)
    ld.add_action(state_estimator)
    ld.add_action(waypoint_marker)
    ld.add_action(yolo_detector)
    ld.add_action(delayed_mission)

    return ld
