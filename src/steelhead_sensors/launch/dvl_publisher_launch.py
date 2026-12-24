from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    """Generate launch description for the Water Linked DVL driver and adapter."""
    declare_parameters_file = DeclareLaunchArgument(
        "parameters_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare("steelhead_sensors"), "config", "dvl.yaml"]
        ),
        description="YAML parameter file for waterlinked_dvl_driver",
    )

    dvl_driver_node = LifecycleNode(
        package="waterlinked_dvl_driver",
        executable="waterlinked_dvl_driver",
        name="dvl",
        namespace="/steelhead/drivers",
        output="screen",
        parameters=[LaunchConfiguration("parameters_file")],
    )

    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=dvl_driver_node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(dvl_driver_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(dvl_driver_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    dvl_twist_publisher = Node(
        package="steelhead_sensors",
        executable="dvl_twist_publisher",
        name="dvl_twist_publisher",
        namespace="/steelhead/drivers/dvl",
        output="screen",
    )

    return LaunchDescription(
        [
            declare_parameters_file,
            dvl_driver_node,
            activate_event,
            configure_event,
            dvl_twist_publisher,
        ]
    )
