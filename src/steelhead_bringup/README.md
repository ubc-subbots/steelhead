# steelhead_bringup
## Description

This package is for creating launch files and utilities needed for launching the entire AUV system in different environments and under different configurations. Nothing new should be defined here, and it should just be launching preexisting nodes in other packages.

## Launch Files

- `barebones_gazebo_launch.py` : All-in-one launch file which launches everything necessary for keyboard operation WITHIN GAZEBO.

    - If the simulation is running really slow, try following the optimization guide in the steelhead_gazebo README.md.

- `localization_visualization_gazebo_launch.py` : Launches a visualization WITHIN GAZEBO of where the robot "thinks" it is, visualized in RViz.

- `pool_test_x_launch.py` : Series of launch files for launching during pool time.

    - `mission`: Runs the BehaviorTree.CPP `mission_runner` in the real pool with onboard hardware drivers, YOLO detection, UKF `state_estimator`, `waypoint_marker`, controls, and rosbag recording. Supports `mission:=<mission_file>`, `robot:=<robot>`, `mission_delay:=<sec>`, `record_bag:=<true|false>`, and `use_dvl:=<true|false>`.
    - `assisted_teleop`: Runs DVL/IMU/depth assisted gamepad teleop in the pool with `control_mux`, unified `pid_controller`, `assisted_teleop_controller`, `controller_teleop` (plus `joy` `game_controller_node`), reactive task server (`waypoint_marker` + `mission_runner` in `reactive_mode:=true`), pool UKF, onboard sensors, and rosbag recording. Run `ros2 run steelhead_teleop task_keyboard_control` in a separate terminal to trigger tasks (`1`/`2`/`3`/`4`) or abort (`space`/`0`/`x`). Supports `robot:=<robot>`, `use_dvl:=<true|false>`, `record_bag:=<true|false>`, `use_controller:=<true|false>`, `device_id:=<id>`, `joy_topic:=<topic>`, and `use_reactive_tasks:=<true|false>`.
    - `sensors`: Launches all of the nodes that publish information from the onboard sensors (currently the imu, cameras, depth sensor, and Water Linked DVL).
    - `hardcode`: Launches nodes that make the robot spin certain thrusters for a certain amount of time.

        - The hardcoded instructions are defined in `steelhead_controls/steelhead_controls/predetermined_thrust.py`.

    - `ssh_teleop`: Launches the nodes that allow for teleoperation (keyboard control) of Steelhead.

        - Because of certain limitations with SSH, the teleop can't be run in a launch file, so do `ros2 launch steelhead_bringup pool_test_ssh_teleop_launch.py` alongside `ros2 run steelhead_teleop ssh_keyboard_teleop` in another terminal session.

- `gazebo_test_x_launch.py` : Series of launch files within Gazebo.

    - `mission`: Runs the BehaviorTree.CPP `mission_runner` inside a Gazebo competition world with YOLO detection, controls, and actuators simulation. Supports `world:=<world_file>` (e.g. `competition_task_gate.world`), `mission:=<mission_file>` (e.g. `gate_only.xml`), and `robot:=<robot>` (e.g. `piranha`, `steelhead`, uses the `robot` folder in `steelhead_controls`). Pass `use_waypoints:=false` to run `hover_at_depth`.
    - `vision`: Launches the basics required for computer vision within the robot, alongside a visualization of what the robot "sees".
    - `hover`: Launches the basics required for the robot to hover in place within the pool, with support for teleoperation.
    - `assisted_teleop`: Launches Gazebo with the UKF, `control_mux`, unified `pid_controller`, `assisted_teleop_controller` (with `use_ukf_velocity_fallback:=true`), `controller_teleop` (plus `joy` `game_controller_node`), reactive task server (`waypoint_marker` + `mission_runner` in `reactive_mode:=true`), and RViz showing all camera perspectives (`config/gazebo_assisted_teleop.rviz`) for testing assisted navigation and pickup tasks in simulation. Run `ros2 run steelhead_teleop task_keyboard_control` in a separate terminal to trigger tasks (`1`/`2`/`3`/`4`) or abort (`space`/`0`/`x`). Supports `world:=<world_file>`, `robot:=<robot>`, `use_controller:=<true|false>`, `device_id:=<id>`, `joy_topic:=<topic>`, `use_rviz:=<true|false>`, and `use_reactive_tasks:=<true|false>`.
    - `hardcode_pipeline`: Runs the same hard coded competition mission (`competition_hardcode.xml`) as the pool test version, but WITHIN GAZEBO.
    - `slam`: Launches the competition Gazebo world, hover controls, keyboard teleop, and the RTAB-Map RGB-D SLAM launch from `steelhead_localization`. Also launches rviz with configurations made to visualize mapping and localization. RTAB-Map-specific parameters and camera transforms are kept in `steelhead_localization/launch/rtab_map_launch.py`.

## Contributors

- Logan Fillo (logan.fillo@gmail.com)
- Dorson Tang (dorsontang123@gmail.com)
