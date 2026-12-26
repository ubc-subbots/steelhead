import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CAMERAS = ("front", "bottom")
POOL_GAINS = {"red": "0.33", "green": "0.75", "blue": "1.0"}


def create_bridge_and_filters(context):
    # Read the switch once so the bridge and filters always agree on the route.
    tint_enabled = LaunchConfiguration("underwater_camera").perform(context) == "true"

    remappings = [
        ("/model/base_link/odometry", "/steelhead/state"),
        ("/imu", "/steelhead/drivers/imu/out"),
        (
            "/front_camera/depth_image",
            "/steelhead/drivers/front_camera/depth/image_raw",
        ),
        ("/front_camera/camera_info", "/steelhead/drivers/front_camera/camera_info"),
        ("/front_camera/points", "/steelhead/drivers/front_camera/points"),
        ("/bottom_camera/camera_info", "/steelhead/drivers/bottom_camera/camera_info"),
    ]
    filters = []

    for camera in CAMERAS:
        gazebo_topic = f"/{camera}_camera/image"
        driver_topic = f"/steelhead/drivers/{camera}_camera/image_raw"
        simulation_topic = f"/steelhead/simulation/{camera}_camera/image_raw"

        remappings.append(
            (gazebo_topic, simulation_topic if tint_enabled else driver_topic)
        )

        if tint_enabled:
            parameters = {
                "input_topic": simulation_topic,
                "output_topic": driver_topic,
            }

            for channel in POOL_GAINS:
                parameters[f"{channel}_gain"] = ParameterValue(
                    LaunchConfiguration(f"{camera}_{channel}_gain"),
                    value_type=float,
                )

            if camera == "front":
                parameters.update(
                    {
                        "depth_topic": "/steelhead/drivers/front_camera/depth/image_raw",
                        "blur_near_m": 1.0,
                        "blur_far_m": 6.0,
                        "max_blur_radius": 4,
                        "haze_beta": 0.151,
                    }
                )

            filters.append(
                Node(
                    package="steelhead_gazebo",
                    executable="camera_passthrough",
                    name=f"{camera}_camera_filter",
                    parameters=[parameters],
                    output="screen",
                )
            )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/model/base_link/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/front_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/front_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/front_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/front_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
            "/bottom_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/bottom_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/world/competition/create@ros_gz_interfaces/srv/SpawnEntity",
        ],
        remappings=remappings,
        output="screen",
    )
    return [bridge, *filters]


def generate_launch_description():
    ld = LaunchDescription()

    ld.add_action(
        DeclareLaunchArgument(
            "world", default_value="cube.world", description="Gazebo world file"
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Set to 'true' to run gazebo headless",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "render_engine",
            default_value=EnvironmentVariable(
                "STEELHEAD_GZ_RENDER_ENGINE", default_value="ogre2"
            ),
            choices=["ogre2", "ogre"],
            description="Gazebo rendering engine; use ogre as a fallback.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "underwater_camera",
            default_value="false",
            choices=["true", "false"],
            description="Apply the RGB pool tint to both simulated driver images.",
        )
    )

    for camera in CAMERAS:
        for channel, default_gain in POOL_GAINS.items():
            ld.add_action(
                DeclareLaunchArgument(
                    f"{camera}_{channel}_gain",
                    default_value="0.45"
                    if (camera, channel) == ("front", "red")
                    else default_gain,
                    description=f"{channel} gain for the {camera} camera (0 to 1).",
                )
            )

    gazebo_dir = get_package_share_directory("steelhead_gazebo")
    gazebo_prefix = get_package_prefix("steelhead_gazebo")

    ld.add_action(
        SetEnvironmentVariable(
            name="GZ_SIM_SYSTEM_PLUGIN_PATH",
            value=[
                EnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", default_value=""),
                os.pathsep + os.path.join(gazebo_prefix, "lib"),
            ],
        )
    )
    ld.add_action(
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=[
                EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
                os.pathsep + os.path.join(gazebo_dir, "gazebo"),
                os.pathsep + os.path.join(gazebo_dir, "gazebo", "models"),
            ],
        )
    )

    gz_args = PythonExpression(
        [
            '" -r -v 1 --render-engine "',
            ' + "',
            LaunchConfiguration("render_engine"),
            '"',
            ' + " "',
            ' + ("-s " if "',
            LaunchConfiguration("headless"),
            '" == "true" else "")',
            ' + " worlds/" + "',
            LaunchConfiguration("world"),
            '"',
        ]
    )
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("ros_gz_sim"),
                    "launch",
                    "gz_sim.launch.py",
                )
            ),
            launch_arguments={"gz_args": gz_args}.items(),
        )
    )
    ld.add_action(OpaqueFunction(function=create_bridge_and_filters))
    return ld
