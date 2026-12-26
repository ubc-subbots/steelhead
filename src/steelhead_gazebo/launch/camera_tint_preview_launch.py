from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    actions = []

    for camera in ("front", "bottom"):
        parameters = {
            "input_topic": f"/steelhead/drivers/{camera}_camera/image_raw",
            "output_topic": f"/test/{camera}_camera_tinted",
        }

        for channel in ("red", "green", "blue"):
            argument_name = f"{camera}_{channel}_gain"

            actions.append(
                DeclareLaunchArgument(
                    argument_name,
                    default_value="1.0",
                    description=f"{camera} camera {channel} gain (0.0 to 1.0)",
                )
            )

            parameters[f"{channel}_gain"] = ParameterValue(
                LaunchConfiguration(argument_name), value_type=float
            )

        actions.append(
            Node(
                package="steelhead_gazebo",
                executable="camera_passthrough",
                name=f"{camera}_camera_filter",
                parameters=[parameters],
                output="screen",
            )
        )

    return LaunchDescription(actions)
