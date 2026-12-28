import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    """Generate launch description for DVL/IMU assisted teleop in the pool."""
    ld = LaunchDescription()

    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="piranha",
        description=(
            "Robot directory name under steelhead_controls/robots "
            "(e.g. piranha, steelhead, cube)"
        ),
    )

    use_dvl_arg = DeclareLaunchArgument(
        "use_dvl",
        default_value="true",
        description="Launch the Water Linked DVL driver and twist adapter",
    )

    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="true",
        description="Record all topics to a rosbag under ~/pool_test_bags",
    )

    use_controller_arg = DeclareLaunchArgument(
        "use_controller",
        default_value="true",
        description="Launch controller_teleop gamepad node",
    )

    device_id_arg = DeclareLaunchArgument(
        "device_id",
        default_value="0",
        description="SDL joystick device ID passed to joy",
    )

    joy_topic_arg = DeclareLaunchArgument(
        "joy_topic",
        default_value="/joy",
        description="Topic carrying standardized sensor_msgs/msg/Joy messages",
    )

    use_reactive_tasks_arg = DeclareLaunchArgument(
        "use_reactive_tasks",
        default_value="true",
        description="Launch waypoint_marker and reactive mission_runner",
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

    state_estimator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_localization"),
                "launch",
                "state_estimator_launch.py",
            )
        ),
        launch_arguments={
            "config_file": "pool_state_estimator_config.yaml",
            "use_sim_time": "false",
        }.items(),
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

    control_mux = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "control_mux_launch.py",
            )
        ),
        launch_arguments={
            "initial_mode": "1",
            "use_sim_time": "false",
        }.items(),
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
            "use_control_mode": "true",
            "output_forces_topic": "/steelhead/controls/pid/input_forces",
        }.items(),
    )

    assisted_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "assisted_teleop_controller_launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": "false",
            "use_ukf_velocity_fallback": "false",
        }.items(),
    )

    controller_teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_teleop"),
                "launch",
                "controller_teleop_launch.py",
            )
        ),
        launch_arguments={
            "launch_joy": "true",
            "device_id": LaunchConfiguration("device_id"),
            "joy_topic": LaunchConfiguration("joy_topic"),
            "initial_mode": "assisted",
            "use_sim_time": "false",
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_controller")),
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
        condition=IfCondition(LaunchConfiguration("use_reactive_tasks")),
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
            "mission": "reactive_tasks.xml",
            "reactive_mode": "true",
            "use_sim_time": "false",
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_reactive_tasks")),
    )

    ld.add_action(robot_arg)
    ld.add_action(use_dvl_arg)
    ld.add_action(record_bag_arg)
    ld.add_action(use_controller_arg)
    ld.add_action(device_id_arg)
    ld.add_action(joy_topic_arg)
    ld.add_action(use_reactive_tasks_arg)
    ld.add_action(bag_record)
    ld.add_action(state_publisher)
    ld.add_action(serial)
    ld.add_action(imu)
    ld.add_action(pressure_sensor)
    ld.add_action(dvl)
    ld.add_action(state_estimator)
    ld.add_action(thrust_allocator)
    ld.add_action(control_mux)
    ld.add_action(pid_controller)
    ld.add_action(assisted_controller)
    ld.add_action(controller_teleop)
    ld.add_action(waypoint_marker)
    ld.add_action(mission_runner)

    return ld
