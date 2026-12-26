import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    ld = LaunchDescription()

    world_arg = DeclareLaunchArgument(
        "world",
        default_value="prequalification.world",
        description=(
            "Gazebo world file name in steelhead_gazebo/worlds "
            "(e.g. prequalification.world, competition.world, uae_competition.world)"
        ),
    )

    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="piranha",
        description=(
            "Robot directory name under steelhead_controls/robots (e.g. piranha, steelhead)"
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

    keyboard_teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_teleop"),
                "launch",
                "keyboard_teleop_launch.py",
            )
        )
    )

    controller_teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("steelhead_teleop"),
                "launch",
                "controller_teleop_launch.py",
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

    ld.add_action(world_arg)
    ld.add_action(robot_arg)
    ld.add_action(gazebo)
    ld.add_action(thrust_allocator)
    ld.add_action(keyboard_teleop)
    # ld.add_action(controller_teleop)
    ld.add_action(actuators_simulation)

    return ld
