import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    world_arg = DeclareLaunchArgument(
        "world",
        default_value="prequalification.world",
        description="Gazebo world file name in steelhead_gazebo/worlds or absolute path",
    )

    mission_arg = DeclareLaunchArgument(
        "mission",
        default_value="prequalification.xml",
        description="Behavior tree XML file in steelhead_mission/missions or absolute path",
    )

    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="piranha",
        description=(
            "Robot directory name under steelhead_controls/robots (e.g. piranha, steelhead)"
        ),
    )

    use_waypoints_arg = DeclareLaunchArgument(
        "use_waypoints",
        default_value="false",
        description=(
            "Use UKF state_estimator and waypoint_marker instead of hover_at_depth"
        ),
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

    thrust_allocator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_controls"),
                "launch",
                "thrust_allocator_launch.py",
            )
        ),
        launch_arguments={
            "robot": LaunchConfiguration("robot")
        }.items(),
    )

    hover_script = Node(
        package="steelhead_controls",
        executable="hover_at_depth",
        parameters=[{"depth": 1.0, "hold_yaw": True}],
        namespace="steelhead",
        condition=UnlessCondition(LaunchConfiguration("use_waypoints")),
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
        launch_arguments={"use_sim_time": "true"}.items(),
        condition=IfCondition(LaunchConfiguration("use_waypoints")),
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
        condition=IfCondition(LaunchConfiguration("use_waypoints")),
    )

    rviz_config_file = os.path.join(
        get_package_share_directory("steelhead_bringup"),
        "config",
        "gazebo_cv_test.rviz",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file, "--ros-args", "--log-level", "WARN"],
        parameters=[{"use_sim_time": True}],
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
            "use_sim_time": "true",
        }.items(),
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

    actuators_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_gazebo"),
                "launch",
                "actuators_simulation_launch.py",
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
        launch_arguments={
            "robot": LaunchConfiguration("robot"),
            "use_sim_time": "true",
        }.items(),
    )

    ld.add_action(world_arg)
    ld.add_action(mission_arg)
    ld.add_action(robot_arg)
    ld.add_action(use_waypoints_arg)
    ld.add_action(gazebo)
    ld.add_action(state_publisher)
    ld.add_action(thrust_allocator)
    ld.add_action(hover_script)
    ld.add_action(pid_controller)
    ld.add_action(state_estimator)
    ld.add_action(waypoint_marker)
    ld.add_action(rviz)
    ld.add_action(mission_runner)
    ld.add_action(yolo_detector)
    ld.add_action(actuators_simulation)

    return ld
