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
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CAMERAS = ("front", "bottom")

# Tuned by eye against a pool photo, not a measured calibration.
POOL_GAINS = {"red": "0.30", "green": "0.68", "blue": "1.0"}
EXPOSURE = "1.8"

# The real bottom camera has no depth. Its simulated depth is only for the
# filter: the leading underscore hides the topic from "ros2 topic list".
DEPTH_TOPICS = {
    "front": "/steelhead/drivers/front_camera/depth/image_raw",
    "bottom": "/steelhead/simulation/bottom_camera/_depth/image_raw",
}

DEPTH_EFFECTS = {
    "blur_near_m": (2.0, "Distance in metres where blur starts."),
    "blur_far_m": (9.0, "Distance in metres where blur is strongest."),
    "max_blur_radius": (2, "Strongest blur radius in pixels."),
    "haze_beta": (0.07, "Haze density per metre; 0 turns haze off."),
    "water_red": (5, "Red value of the water colour (0 to 255)."),
    "water_green": (80, "Green value of the water colour (0 to 255)."),
    "water_blue": (180, "Blue value of the water colour (0 to 255)."),
}


def create_bridge_and_filters(context):
    # Read the switch once so the bridge and filters always agree on the route.
    tint_enabled = LaunchConfiguration("underwater_camera").perform(context) == "true"

    remappings = [
        ("/model/base_link/odometry", "/steelhead/state"),
        ("/imu", "/steelhead/drivers/imu/out"),
        ("/front_camera/depth_image", DEPTH_TOPICS["front"]),
        ("/bottom_camera/depth_image", DEPTH_TOPICS["bottom"]),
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

            parameters["exposure"] = ParameterValue(
                LaunchConfiguration("exposure"), value_type=float
            )

            parameters["depth_topic"] = DEPTH_TOPICS[camera]
            for name, (default, _) in DEPTH_EFFECTS.items():
                parameters[name] = ParameterValue(
                    LaunchConfiguration(name), value_type=type(default)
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

    # Without the filter nothing needs this depth, so do not bridge it at all.
    hidden_depth = (
        ["/bottom_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image"]
        if tint_enabled
        else []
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
            *hidden_depth,
        ],
        remappings=remappings,
        output="screen",
    )
    return [bridge, *filters]


def generate_launch_description():

    ld = LaunchDescription()

    world_arg = DeclareLaunchArgument(
        "world", default_value="cube.world", description="Gazebo world file"
    )

    robot_arg = DeclareLaunchArgument(
        "robot",
        default_value="steelhead",
        description=(
            "Robot directory name under steelhead_controls/robots (e.g. steelhead, piranha, cube) to spawn at the origin"
        ),
    )

    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Set to 'true' to run gazebo headless",
    )

    render_engine_arg = DeclareLaunchArgument(
        "render_engine",
        default_value=EnvironmentVariable(
            "STEELHEAD_GZ_RENDER_ENGINE", default_value="ogre2"
        ),
        choices=["ogre2", "ogre"],
        description="Rendering engine for gz sim (ogre2 or ogre). Set STEELHEAD_GZ_RENDER_ENGINE env var, or use 'ogre' as a workaround for GPU/virtualization rendering crashes.",
    )

    underwater_camera_arg = DeclareLaunchArgument(
        "underwater_camera",
        default_value="true",
        choices=["true", "false"],
        description="Apply the underwater filter to both simulated driver images.",
    )

    filter_args = [
        DeclareLaunchArgument(
            f"{camera}_{channel}_gain",
            default_value=default_gain,
            description=f"{channel} gain for the {camera} camera (0 to 1).",
        )
        for camera in CAMERAS
        for channel, default_gain in POOL_GAINS.items()
    ]
    filter_args.append(
        DeclareLaunchArgument(
            "exposure",
            default_value=EXPOSURE,
            description="Brightness of both filtered images; 1.0 is unchanged.",
        )
    )
    filter_args += [
        DeclareLaunchArgument(name, default_value=str(default), description=text)
        for name, (default, text) in DEPTH_EFFECTS.items()
    ]

    # We need to add the models and worlds directories to env so gazebo can find them
    steelhead_gazebo_dir = get_package_share_directory("steelhead_gazebo")

    steelhead_gazebo_prefix = get_package_prefix("steelhead_gazebo")
    add_plugin_path = SetEnvironmentVariable(
        name="GZ_SIM_SYSTEM_PLUGIN_PATH",
        value=[
            EnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", default_value=""),
            os.pathsep + os.path.join(steelhead_gazebo_prefix, "lib"),
        ],
    )

    models_dir = os.path.join(steelhead_gazebo_dir, "gazebo", "models")
    model_resource_dirs = []
    if os.path.isdir(models_dir):
        for root, dirs, files in os.walk(models_dir):
            if "model.config" in files:
                dirs.clear()
                continue
            dirs.sort()
            model_resource_dirs.append(root)

    grp = "GZ_SIM_RESOURCE_PATH"
    add_resource_path = SetEnvironmentVariable(
        name=grp,
        value=[
            EnvironmentVariable(grp, default_value=""),
            os.pathsep + os.path.dirname(steelhead_gazebo_dir),
            os.pathsep + os.path.join(steelhead_gazebo_dir, "gazebo"),
            *(os.pathsep + d for d in model_resource_dirs),
        ],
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

    gazebo_sim = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    bridge_and_filters = OpaqueFunction(function=create_bridge_and_filters)

    urdf_path = PathJoinSubstitution(
        [
            FindPackageShare("steelhead_controls"),
            "robots",
            LaunchConfiguration("robot"),
            "model.urdf",
        ]
    )

    spawn_model = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-file",
            urdf_path,
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.0",
        ],
        output="screen",
    )

    ld.add_action(world_arg)
    ld.add_action(robot_arg)
    ld.add_action(headless_arg)
    ld.add_action(render_engine_arg)
    ld.add_action(underwater_camera_arg)
    for filter_arg in filter_args:
        ld.add_action(filter_arg)
    ld.add_action(add_resource_path)
    ld.add_action(add_plugin_path)
    ld.add_action(gazebo_sim)
    ld.add_action(spawn_model)
    ld.add_action(bridge_and_filters)
    return ld
