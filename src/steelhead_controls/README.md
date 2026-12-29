# steelhead_controls

## Description

This package contains the nodes related to the control system.

## Usage

### Arduino

These are sketeches to be uploaded on the board holding the sensors for communication with the main computer. For information on how the onboard computer should be configured, check the [Notion guide](https://app.notion.com/p/subbots/Hardware-Guide-connecting-to-AUV-1be8c60b4369804ba01ad3bc5f43e8bc).


### Thrust Allocation

To launch the `thrust_allocator` node, use the following command

    ros2 launch steelhead_controls thrust_allocator_launch.py robot:=<ROBOT>

Where `<ROBOT>` is the robot directory name under `steelhead_controls/robots`, which supplies `thruster_config.yaml`. 

### Waypoint Marker

To run the waypoint marker node, run

        ros2 launch steelhead_controls waypoint_marker_launch.py

### Trajectory Generator

To run the Trajectory Generator node, run

        ros2 launch steelhead_controls trajectory_generator_launch.py

### Robot State Publisher

To launch the `robot_state_publisher` node with a robot model:

    ros2 launch steelhead_controls state_publisher_launch.py robot:=<ROBOT>

Where `<ROBOT>` is the robot directory name under `steelhead_controls/robots` containing `model.urdf`.

### Control Mux, Unified PID & Assisted Teleop Controller

To launch the wrench arbiter, unified PID controller, and DVL/IMU assisted teleoperation setpoint generator:

    ros2 launch steelhead_controls control_mux_launch.py initial_mode:=1
    ros2 launch steelhead_controls pid_controller_launch.py robot:=<ROBOT> use_control_mode:=true
    ros2 launch steelhead_controls assisted_teleop_controller_launch.py

All PID gains and velocity/wrench limits live in a single `robots/<ROBOT>/pid_config.yaml`. Pass `use_sim:=true` to `assisted_teleop_controller_launch.py` in Gazebo simulation when direct Water Linked DVL reports are absent.

## Nodes

- `thrust_allocator` : A standalone node which subscribes to the desired forces and torques to act upon the AUV and publishes an array which contains the allocated forces and associated PWM signals given to each thruster based on the config file passed in on launch

  ### Subscribed Topics

  - `controls/input_forces` (`geometry_msgs/msg/Wrench.msg`) : Input forces and torques

  ### Published Topics

  - `controls/output_forces` (`std_msgs/msg/Float64MultiArray.msg`) : Forces corresponding to each thruster
  - `controls/signals` (`std_msgs/msg/Float64MultiArray.msg`): PWM signals corresponding to each thruster

  ### Parameters (defined in input config)

  - `num_thrusters` (`int32`): The number of thrusters in the configuration
  - `ti.contrib.x/y/z` (`float32`): The x/y/z-axis contribution of thruster `i`
  - `ti.lx/ly/lz` (`float32`): The x/y/z-length of thruster `i` from the AUV's centre of mass
  - `ti.help.x/y/z` (`float32`): How much thruster `i` spins when given an x/y/z force (used for irregular thruster placements)

  ### Notes

  - In the config file, you MUST define the thrusters `t1,...,tn` in the config file where `n = num_thrusters`. See the config file for examples of this configuration
  - You can configure up to **8** thrusters.
  - In the `config.yaml`, the root key must be the full name of the node being configured
  - Here is a diagram showing how to parameterize a thruster (assume it's in the `z = 0` plane of the centre of mass)
    ![Thruster Config](../../assets/thruster_config.jpg)  
    Be aware that in this example `t1.ly` would be negative, `t1.lx` would be positive, and `t1.contrib.x`, `t1.contrib.y` would both also be positive.

- `waypoint_marker` : A standalone node that monitors whether a set waypoint has been achieved, and publishes waypoint information and error to target.

  ### Subscribed Topics

  - `controls/ukf/odometry/filtered` (`nav_msgs/Odometry`) : AUV state
  - `controls/waypoint_marker/set` (`steelhead_interfaces/Waypoint`) : Target waypoint

  ### Published Topics

  - `controls/waypoint_marker/current_goal` (`steelhead_interfaces/Waypoint`) : Current target waypoint
  - `controls/input_pose` (`geometry_msgs/Pose`) : Error to target pose. For navigation.
  - `controls/waypoint_marker/goal_pose` (`geometry_msgs/PoseStamped`) : Active target waypoint pose for RViz `Pose` display.
  - `controls/waypoint_marker/path` (`nav_msgs/Path`) : History of waypoint poses for RViz `Path` display.

  ### Notes

  - Initially, no goal is set (zero position error and an identity quaternion are published to `input_pose`).
  - When a goal is set, the waypoint marker continuously monitors AUV state to determine whether the goal is achieved
    - If a goal is set, attempts to set the same goal (same pose, type, duration, and position tolerance) are ignored
    - After a goal is achieved, it continues holding the last achieved waypoint pose on `input_pose` until a new goal is set
    - Success is determined by the 'current_goal' topic, in the 'success' field of the waypoint messages

- `trajectory_generator` : A standalone node that generates a set of waypoints based on current pose, destination pose, and trajectory type.

  ### Subscribed Topics

  - `controls/ukf/odometry/filtered` (`nav_msgs/Odometry`) : AUV state
  - `controls/waypoint_marker/current_goal` (`steelhead_interfaces/Waypoint`) : Current target waypoint
  - `controls/trajectory_generator/set` (`steelhead_interfaces/ObjectOffset`) : Current destination and object type
  - `controls/trajectory_generator/set_type` (`steelhead_interfaces/TrajectoryType`) : Current trajectory type

  ### Published Topics

  - `controls/waypoint_marker/set` (`steelhead_interfaces/Waypoint`) : Set current target waypoint

  ### Notes

  - Initially, trajectory type is 'START'. It publishes a waypoint that is always +0.5 rad in yaw of the current pose, causing the AUV to turn around slowly.
  - Other nodes (e.g. the Mission Planner) decide when to start the next stage, and change trajectory type to 'GATE'
  - When trajectory type is 'GATE', the trajectory generator sets the gate pose to be the destination pose
    - More specifically, it gets the AUV to turn towards the gate and move forward, as well as manage the depth
    - TODO: make an actual trajectory


- `hover_at_depth` : A node that keeps the robot upright at a certain depth from the surface of the water.

  ### Subscribed Topics

  - `drivers/imu/out` (`sensor_msgs/Imu`) : Orientation of the IMU (and by extension Steelhead.)
  - `drivers/depth_sensor` (`steelhead_interfaces/msg/DepthSensor`) : Contains depth, pressure and temperature. Depth is the only value used.
  - `controls/hover_adjust` (`steelhead_interfaces/msg/HoverAdjustment`) : Optionally uses input forces for navigating while hovering and keeping upright. If partial adjustment is configured, only yaw (if toggled) and x and y force should be adjusted, as other adjustments are handled by the hover script. Otherwise, full overrides essentially shut down the hover functionality.

  ### Published Topics

  - `controls/input_pose` (`geometry_msgs/Pose`) : Error to target pose for the PID controller.

  ### Notes

  - A target depth to maintain is expected as input to the node via the `depth` parameter, but a default value of 0.5m will be assigned if not specified. If a negative value or zero is provided, it's assumed that depth should not be considered and the script will only adjust for orientation.
  - If desired, yaw can be adjusted via the `hold_yaw` parameter. This is defaulted to false if not provided, since it's unusual for yaw to be controlled via pid.
  - The vehicle base frame defaults to `base_link` via the `base_frame` parameter. The node listens to `/tf` to transform the IMU orientation and depth sensor lever-arm offsets into the vehicle's base frame.
  - Adjustments published to hover_adjust should terminate with a zeroed wrench when finished, else it will continue onward. The final message should also be a partial adjustment.

- `pid_controller` : Unified PID controller for both autonomous missions (`input_pose`) and assisted teleop (`assisted/setpoint`). All position, attitude, cascaded velocity, and limit parameters live in `robots/<ROBOT>/pid_config.yaml`.

  ### Subscribed Topics
  - `/steelhead/controls/input_pose` (`geometry_msgs/msg/Pose`) : Pose error used directly when `use_control_mode` is `false`, or in `AUTO` mode when `use_control_mode` is `true`.
  - `/steelhead/controls/assisted/setpoint` (`steelhead_interfaces/msg/ControlSetpoint`) : Per-axis setpoint from `assisted_teleop_controller` (used in `ASSISTED` mode).
  - `/steelhead/controls/active_mode` (`steelhead_interfaces/msg/ControlMode`, transient local) : Resets integrators and gates active inputs when `use_control_mode` is `true`.

  ### Published Topics
  - `/steelhead/controls/input_forces` (`geometry_msgs/msg/Wrench`) : Output forces and torques when `use_control_mode` is `false` (overridable via `output_forces_topic`).
  - `/steelhead/controls/assisted/input_forces` (`geometry_msgs/msg/Wrench`) : `ASSISTED` mode output when `use_control_mode` is `true` (overridable via `assisted_output_forces_topic`).
  - `/steelhead/controls/auto/input_forces` (`geometry_msgs/msg/Wrench`) : `AUTO` mode output when `use_control_mode` is `true` (overridable via `auto_output_forces_topic`).

  ### Parameters
  - `force_{x,y,z,roll,pitch,yaw}_{p,i,d}` : Position and attitude PID gains.
  - `vel_{x,y,z}_{p,i,d}` : Inner linear velocity PID gains used in `MODE_VELOCITY` and `MODE_CASCADED`.
  - `kp_xy_pos`, `kp_z_pos` : Outer position-to-velocity gains for `MODE_CASCADED`.
  - `max_vx`, `max_vy`, `max_vz`, `max_hold_vel` : Velocity clamps (m/s).
  - `max_force_{x,y,z}`, `max_torque_{x,y,z}` : Wrench clamps applied in setpoint / `use_control_mode` modes.
  - `use_control_mode` (`bool`, default `false`) : Gates inputs by `active_mode` for shared `ASSISTED`/`AUTO` control.
  - `output_forces_topic` (`string`, default `/steelhead/controls/input_forces`).
  - `assisted_output_forces_topic` (`string`, default `/steelhead/controls/assisted/input_forces`).
  - `auto_output_forces_topic` (`string`, default `/steelhead/controls/auto/input_forces`).

- `control_mux` : Wrench arbiter that acts as the sole publisher to `/steelhead/controls/input_forces`, switching cleanly between manual, assisted, autonomous, and estop modes with a command timeout watchdog.

  ### Subscribed Topics
  - `mode` (`steelhead_interfaces/msg/ControlMode`) : Requested active control mode.
  - `assisted/input_forces` (`geometry_msgs/msg/Wrench`) : `ASSISTED` mode `pid_controller` output.
  - `auto/input_forces` (`geometry_msgs/msg/Wrench`) : `AUTO` mode `pid_controller` output.
  - `manual/input_forces` (`geometry_msgs/msg/Wrench`) : Manual teleop wrench source.

  ### Published Topics
  - `input_forces` (`geometry_msgs/msg/Wrench`) : Selected wrench forwarded to `thrust_allocator`.
  - `active_mode` (`steelhead_interfaces/msg/ControlMode`, transient local) : Currently active control mode.

  ### Parameters
  - `initial_mode` (`int`, default `1`) : Initial `ControlMode` (`0=MANUAL`, `1=ASSISTED`, `2=AUTO`, `3=ESTOP`).
  - `command_timeout_sec` (`double`, default `0.5`) : Timeout before zeroing output when the active source stalls.
  - `watchdog_rate_hz` (`double`, default `20.0`) : Watchdog check frequency.

- `assisted_teleop_controller` : Sensor/lock manager for assisted teleoperation. Manages roll/pitch leveling, heading lock, depth lock (pressure sensor), altitude lock (DVL bottom-track altitude with automatic dropout fallback to depth lock), velocity assist/braking (DVL FRD rotated to FLU `base_link`), and XY station-keeping, publishing `ControlSetpoint` messages to the unified `pid_controller`.

  ### Subscribed Topics
  - `controls/ukf/odometry/filtered` (`nav_msgs/msg/Odometry`) : Fused pose and velocity estimate.
  - `drivers/imu/out` (`sensor_msgs/msg/Imu`) : IMU orientation fallback (TF-transformed to `base_link`).
  - `drivers/depth/pose` (`geometry_msgs/msg/PoseWithCovarianceStamped`) : Lever-arm compensated depth from `depth_pose_publisher` (Z in `odom`, negative below surface).
  - `drivers/dvl/velocity_report` (`marine_acoustic_msgs/msg/Dvl`) : Validated bottom-track altitude.
  - `drivers/dvl/twist` (`geometry_msgs/msg/TwistWithCovarianceStamped`) : Covariance-filtered bottom-track linear velocity.
  - `teleop/cmd_vel` (`geometry_msgs/msg/Twist`) : Desired body-frame velocity (`linear.{x,y,z}`, `angular.z`).
  - `controls/active_mode` (`steelhead_interfaces/msg/ControlMode`, transient local) : Schedules PID integrator reset and latches current targets when entering `ASSISTED` mode.

  ### Published Topics
  - `controls/assisted/setpoint` (`steelhead_interfaces/msg/ControlSetpoint`) : Per-axis control setpoint for the unified `pid_controller` (published while in `ASSISTED` mode).
  - `controls/assisted/state` (`steelhead_interfaces/msg/AssistState`) : Active locks, target setpoints, and sensor validity flags.

  ### Services
  - `controls/assisted/set_mode` (`steelhead_interfaces/srv/SetAssistMode`) : Toggles lock modes and latches or overrides target depth, altitude, heading, and XY position.

  ### Parameters
  - `use_sim` (`bool`, default `false`) : Uses UKF twist when direct DVL reports are absent (for Gazebo simulation).
  - `pos_hold_settle_speed` (`double`, default `0.05`) : Horizontal speed threshold (m/s) below which XY position hold latches after stick release (brakes in velocity mode above this speed).
  - Timeouts, depth/altitude bounds, manual feedforward scales, and initial lock states (all PID gains live in `pid_config.yaml`).

## Services

- `actuators_command` : A service for communicating with the actuators enclosure. Expects certain strings defined on the arduino to operate.

  ### Serviced Topics

  - `actuators_command` (`string`) : Actuator command.

  ### Notes

  - To utilize this service, remember to start it up using `actuators_command_server_launch.py`.
  - This system relies on an arduino connected to `/dev/arduino` with a baud rate of 115200.
  - The service will respond with the status of whether or not writing the serial communication was successful or not.
  - There are preset commands that the Ardunio board expects set as enumerations in `src/steelhead_interfaces/srv/ActuatorsCommand.srv`. These are defined in the `ardunio` repository in `ubc-subbots`.

## Contributors

- Logan Fillo (logan.fillo@gmail.com)
- Jared Chan (jaredchan42@gmail.com)
- Dorson Tang (dorsontang123@gmail.com)
