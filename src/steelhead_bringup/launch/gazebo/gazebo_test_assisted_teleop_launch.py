import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for assisted teleop in Gazebo simulation."""
    ld = LaunchDescription()

    world_arg = DeclareLaunchArgument(
        "world",
        default_value="uae_competition.world",
        description="Gazebo world file name in steelhead_gazebo/worlds or absolute path",
    )

    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="piranha",
        description=(
            "Robot directory name under steelhead_controls/robots "
            "(e.g. piranha, steelhead, cube)"
        ),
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

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz with all camera perspectives",
    )

    use_reactive_tasks_arg = DeclareLaunchArgument(
        "use_reactive_tasks",
        default_value="true",
        description="Launch waypoint_marker and reactive mission_runner",
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_gazebo"),
                "launch",
                "gazebo_launch.py",
            )
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "robot": LaunchConfiguration("robot"),
        }.items(),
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
            "use_sim_time": "true",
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
            "config_file": "state_estimator_config.yaml",
            "use_sim_time": "true",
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
            "use_sim_time": "true",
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
            "use_sim_time": "true",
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
            "use_sim_time": "true",
            "use_ukf_velocity_fallback": "true",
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
            "use_sim_time": "true",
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
        launch_arguments={"use_sim_time": "true"}.items(),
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
            "use_sim_time": "true",
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_reactive_tasks")),
    )

    actuators_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_gazebo"),
                "launch",
                "actuators_simulation_launch.py",
            )
        )
    )

    rviz_config_file = os.path.join(
        get_package_share_directory("steelhead_bringup"),
        "config",
        "gazebo_assisted_teleop.rviz",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    ld.add_action(world_arg)
    ld.add_action(robot_arg)
    ld.add_action(use_controller_arg)
    ld.add_action(device_id_arg)
    ld.add_action(joy_topic_arg)
    ld.add_action(use_rviz_arg)
    ld.add_action(use_reactive_tasks_arg)
    ld.add_action(gazebo)
    ld.add_action(state_publisher)
    ld.add_action(state_estimator)
    ld.add_action(thrust_allocator)
    ld.add_action(control_mux)
    ld.add_action(pid_controller)
    ld.add_action(assisted_controller)
    ld.add_action(controller_teleop)
    ld.add_action(waypoint_marker)
    ld.add_action(mission_runner)
    ld.add_action(actuators_simulation)
    ld.add_action(rviz)

    return ld
