from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    LaunchConfiguration,
    NotSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Launch the UAE field in Gazebo with the full control stack and autonomy.
def generate_launch_description():
    # The group keeps use_rviz off for the team's launch file only, we open our own
    simulation = GroupAction(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("steelhead_bringup"),
                            "launch",
                            "gazebo_test_assisted_teleop_launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "world": LaunchConfiguration("world"),
                    "robot": LaunchConfiguration("robot"),
                    "use_controller": LaunchConfiguration("use_controller"),
                    "use_rviz": "false",
                    "headless": LaunchConfiguration("headless"),
                    "underwater_camera": LaunchConfiguration("underwater_camera"),
                    # Stop everything when Gazebo closes. Leftover nodes would also
                    # connect to the next Gazebo and break the position estimate
                    "on_exit_shutdown": "true",
                }.items(),
            )
        ]
    )

    config = PathJoinSubstitution([FindPackageShare("steelhead_uwr"), "config"])

    # Gives the team's PID controller our softer gains as soon as it runs
    gains_file = PathJoinSubstitution([config, "simulation_gains.yaml"])
    softer_gains = ExecuteProcess(
        cmd=["ros2", "param", "load", "--no-daemon", "--timeout", "60"]
        + ["/steelhead/controls/pid_controller", gains_file],
    )

    autonomy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("steelhead_uwr"), "launch", "autonomy_launch.py"]
            )
        ),
        launch_arguments={
            "sensors_file": LaunchConfiguration("sensors_file"),
            "use_sim_time": "true",
        }.items(),
    )

    keyboard = Node(
        package="steelhead_uwr",
        executable="keyboard_drive",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_keyboard")),
    )

    # Shows both cameras and what the tasks detect in them
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", PathJoinSubstitution([config, "edge.rviz"])],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(
            AndSubstitution(
                LaunchConfiguration("use_rviz"),
                NotSubstitution(LaunchConfiguration("headless")),
            )
        ),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="uae_competition.world",
                description="World file name in steelhead_gazebo/worlds",
            ),
            DeclareLaunchArgument(
                "robot",
                default_value="piranha",
                description="Robot directory name under steelhead_controls/robots",
            ),
            DeclareLaunchArgument(
                "use_controller",
                default_value="false",
                description="Launch the gamepad node, to take over by hand",
            ),
            DeclareLaunchArgument(
                "use_keyboard",
                default_value="false",
                description="Drive with the keyboard in the Gazebo window",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Show the cameras in RViz, unless headless is true",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run Gazebo without its window",
            ),
            DeclareLaunchArgument(
                "underwater_camera",
                default_value="false",
                choices=["true", "false"],
                description="Make the camera pictures look like they are in a pool",
            ),
            DeclareLaunchArgument(
                "sensors_file",
                default_value=PathJoinSubstitution([config, "sensors_simulation.yaml"]),
                description="Path to the camera and DVL settings",
            ),
            simulation,
            softer_gains,
            autonomy,
            keyboard,
            rviz,
        ]
    )
