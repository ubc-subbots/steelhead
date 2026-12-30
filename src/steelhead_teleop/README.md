# steelhead_teleop
## Description

This package is for teleoperation (i.e manual control) of the AUV.

## Usage

To launch the keyboard teleoperation simulation of the AUV, use the following command

    ros2 launch steelhead_bringup barebones_gazebo_launch.py

This will open up Gazebo and allow you to control the AUV with a keyboard, below are the key controls 

<kbd>W</kbd>/<kbd>S</kbd> : Forwards/Backwards (X-Axis)  
<kbd>A</kbd>/<kbd>D</kbd> : Left/Right (Y-Axis)  
<kbd>Q</kbd>/<kbd>Z</kbd> : Up/Down (Z-Axis)  
<kbd>←</kbd>/<kbd>→</kbd> : Rotate Left/Right (Around Z-Axis / Yaw)  
<kbd>e</kbd>/<kbd>c</kbd> : Rotate Up/Down (Around Y-Axis / Pitch)    
<kbd>↑</kbd>/<kbd>↓</kbd> : Rotate Left/Right (Around X-Axis / Roll)   
<kbd>o</kbd>/<kbd>p</kbd> : Shoot Left/Right Torpedo (requires `steelhead_controls/actuators_command.cpp` to be running)  
<kbd>k</kbd>/<kbd>l</kbd> : Open/Close Claw (requires `steelhead_controls/actuators_command.cpp` to be running) 

These bindings are defined in one place, `steelhead_teleop/key_bindings.py`.

### Another control scheme

To launch the publisher for controlling the Teensy

    ros2 run steelhead_teleop key_publisher

It publishes to the `/motor_control` topic that the Teensy listens to. Key controls:  
<kbd>R</kbd>/<kbd>F</kbd> : Increment/Decrement power level of TL  
<kbd>T</kbd>/<kbd>G</kbd> : Increment/Decrement power level of BL  
<kbd>Y</kbd>/<kbd>H</kbd> : Increment/Decrement power level of M  
<kbd>U</kbd>/<kbd>J</kbd> : Increment/Decrement power level of BR
<kbd>I</kbd>/<kbd>K</kbd> : Increment/Decrement power level of TR  
<kbd>W</kbd>/<kbd>S</kbd> : Increment/Decrement power level of BL and BR
<kbd>S</kbd>/<kbd>D</kbd> : Increment/Decrement power level of M
<kbd>C</kbd>/<kbd>X</kbd> : Increment/Decrement power level of TL and TR
<kbd>Q</kbd>/<kbd>E</kbd> : (Increment/Decrement)/(Decrement/Increment) power level of BR and BL  

where 'T/B/M' stand for 'Top', 'Bottom', and 'Middle', and 'L/R' stand for 'Left' and 'Right'. Bottom thrusters are front-facing, while top thrusters are sky-facing. Middle thruster is pointed sideways. 

## Nodes

- `keyboard_teleop` : A standalone node which listens on keyboard events and publishes forces corresponding to these events
    ### Published Topics
    - `/steelhead/controls/input_forces` (`geometry_msgs/msg/Wrench.msg`) : The wrench message which acts upon the body of the AUV

    ### Notes
    - This node will try to connect to the actuators service, but will not fail if it is not connected. It will instead display a warning message, but for simulation and non actuators purposes, this is fine.

- `keyboard_pid_teleop` / `ssh_keyboard_pid_teleop` : Keyboard teleop through the PID: instead of raw forces, they publish partial hover adjustments that nudge the hover_at_depth setpoint, so the controller keeps stabilizing depth and attitude while you drive. 
    ### Published Topics
    - `/steelhead/controls/hover_adjust` (`steelhead_interfaces/msg/HoverAdjustment.msg`) : The adjustment applied to hover_at_depth's target pose 

- `controller_teleop` : Gamepad teleop node consuming standardized `sensor_msgs/msg/Joy` messages (works with any standard game controller). Launching `controller_teleop_launch.py` automatically starts ROS 2 `joy`'s `game_controller_node` translator. On Linux/WSL2, ensure your user belongs to the `input` group (`sudo usermod -aG input $USER`) so SDL2 can read `/dev/input/event*`.

    ### Usage
    ```bash
    ros2 launch steelhead_teleop controller_teleop_launch.py
    ```

    ### Subscribed Topics
    - `/joy` (`sensor_msgs/msg/Joy`) : Standardized controller state from `joy`'s `game_controller_node` (configurable via `joy_topic`)
    - `/steelhead/controls/active_mode` (`steelhead_interfaces/msg/ControlMode`, transient local) : Active mode feedback from `control_mux`
    - `/steelhead/controls/assisted/state` (`steelhead_interfaces/msg/AssistState`) : Live lock states and sensor validity feedback

    ### Published Topics
    - `/steelhead/teleop/cmd_vel` (`geometry_msgs/msg/Twist`) : Desired body-frame velocity in `ASSISTED` mode
    - `/steelhead/controls/manual/input_forces` (`geometry_msgs/msg/Wrench`) : Raw wrench command in `MANUAL` mode (configurable via `manual_wrench_topic`)
    - `/steelhead/controls/mode` (`steelhead_interfaces/msg/ControlMode`) : Mode switch requests sent to `control_mux`

    ### Service Clients
    - `/steelhead/controls/assisted/set_mode` (`steelhead_interfaces/srv/SetAssistMode`) : Toggles locks and nudges depth/altitude targets

    ### Default Gamepad Mapping (`game_controller_node`)
    | Input | Action |
    | --- | --- |
    | Left Stick Y / X | Surge / Sway velocity (or force in `MANUAL`) |
    | Right Stick X | Yaw rate (or torque in `MANUAL`) |
    | Right Stick Y | Pitch torque (`MANUAL` only) |
    | R2/RT / L2/LT | Up / Down velocity (or force in `MANUAL`) |
    | `Cross` / `A` | Toggle depth lock (pressure sensor) |
    | `Circle` / `B` | Toggle altitude lock (DVL bottom-track) |
    | `Square` / `X` | Toggle heading lock (IMU) |
    | `Triangle` / `Y` | Toggle XY position hold |
    | `Share` / `Back` | `ESTOP` (zero wrench) |
    | `Options` / `Start` | Assisted hover takeover (switch to `ASSISTED`, latch current state) |
    | `L1` / `LB` | Toggle velocity assist / active braking |
    | `R1` / `RB` | Toggle `ASSISTED` ↔ `MANUAL` control mode |
    | D-Pad Up / Down | Step target depth or altitude |

- `sim_thrust_mapper` : A standalone node which takes in input from the thrust allocator and multiplexes it to the gazebo driver topic for each simulated thruster

    ### Subscribed Topics
    - `/steelhead/controls/output_forces` (`std_msgs/msg/Float64MultiArray.msg`) : Control output, must be num_thrusters in length

    ### Published Topics
    - `/steelhead/gazebo_drivers/thruster_<N>` (`geometry_msgs/msg/Wrench.msg`) : A wrench message for each thruster, only the X axis force is used as it assumes all thruster's X axis is aligned to where their propeller's produce positive force

    ### Parameters
    - `num_thrusters` (`integer`): Number of thrusters to map the control output to

- `key_publisher` : A standalone node which listens on keyboard events and publishes interge values corresponding to power levels of thrusters
    ### Published Topics
    - `/motor_control` (`std_msgs/msg/UInt32`) : The unsigned integer message which consists of six 5-bit integers representing the power levels of the six thrusters.

- `thruster_mapper_test` : Interactive keyboard test tool that fires one thruster at a time (keys `1`–`8`, `r` to toggle direction, `+/-` to adjust power, `space` to stop) to map physical thrusters to indices `0`–`7`.
    ### Published Topics
    - `/motor_control` (`std_msgs/msg/UInt64`) : Packed 64-bit signal with bit 63 valid marker and eight 5-bit thruster power levels.

- `task_keyboard_control` : Interactive keyboard commander for triggering and preempting reactive BehaviorTree tasks served by `mission_runner` (`reactive_mode:=true`). Note that moving the PS4 sticks or triggers while in `AUTO` mode automatically preempts back to `ASSISTED` when `controller_teleop`'s `stick_override_auto` parameter is enabled (default `true`).
    ### Usage
    ```bash
    ros2 run steelhead_teleop task_keyboard_control
    ```
    ### Key Bindings
    | Key | Action |
    | --- | --- |
    | `w` / `s` | Forward / backward (X velocity in `ASSISTED`, force in `MANUAL`; preempts `AUTO`) |
    | `a` / `d` | Sway left / right (Y velocity in `ASSISTED`, force in `MANUAL`; preempts `AUTO`) |
    | `↑` / `↓` | Heave up / down (Z velocity in `ASSISTED`, force in `MANUAL`; preempts `AUTO`) |
    | `←` / `→` | Yaw left / right (CCW / CW angular rate in `ASSISTED`, torque in `MANUAL`; preempts `AUTO`) |
    | `1` | Trigger `dive_3m_forward_2m` |
    | `2` | Trigger `sway_right_3_2m` |
    | `3` | Trigger `forward_4m_sway_right_3m` |
    | `4` | Trigger `return_to_origin_and_surface` |
    | `space` / `0` | Abort active task and switch to `ASSISTED` |
    | `x` | Abort active task and switch to `ESTOP` |
    ### Published Topics
    - `/steelhead/teleop/cmd_vel` (`geometry_msgs/msg/Twist`) : Backup velocity commands while drive keys are held 
    - `/steelhead/controls/manual/input_forces` (`geometry_msgs/msg/Wrench`) : Backup manual wrench commands when `active_mode` is `MANUAL`
    - `/steelhead/mission/task` (`std_msgs/msg/String`) : Task ID trigger or `"abort"`
    - `/steelhead/controls/mode` (`steelhead_interfaces/msg/ControlMode`) : Mode switch request on abort or drive preemption (`ASSISTED` / `ESTOP`)
    ### Subscribed Topics
    - `/steelhead/controls/active_mode` (`steelhead_interfaces/msg/ControlMode`, transient local) : Live mode feedback from `control_mux`
    - `/steelhead/mission/state` (`std_msgs/msg/String`) : Deduplicated task runner status updates

- `course_minimap` : Renders a GTA V-style radar minimap image of the UAE competition course (`10 m x 6 m` pool, launch zone, harbour gate, pier/hull wall, search grid + props, yellow pipeline + valve/socket) with live robot heading, breadcrumb trail, active waypoint route, and bottom telemetry HUD for docking inside RViz.
    ### Subscribed Topics
    - `/steelhead/controls/ukf/odometry/filtered` (`nav_msgs/msg/Odometry`) : Filtered robot pose for icon, rotation, trail, and HUD telemetry (configurable via `odom_topic`)
    - `/steelhead/controls/waypoint_marker/goal_pose` (`geometry_msgs/msg/PoseStamped`) : Active waypoint target blip (configurable via `goal_topic`)
    - `/steelhead/controls/waypoint_marker/path` (`nav_msgs/msg/Path`) : Active waypoint GPS route line (configurable via `path_topic`)
    - `/steelhead/controls/active_mode` (`steelhead_interfaces/msg/ControlMode`, transient local) : Active mode pill on the HUD (configurable via `mode_topic`)
    ### Published Topics
    - `/steelhead/teleop/course_minimap` (`sensor_msgs/msg/Image`, `bgr8`) : Rendered minimap image (configurable via `image_topic`)
    ### Key Parameters
    - `heading_up` (`bool`, default `true`) : Heading-up GTA V radar (`true`) or fixed upright pool map (`false`)
    - `width`, `height`, `hud_height` (`int`, defaults `480`, `480`, `64`) : Output image dimensions and bottom HUD height
    - `pixels_per_meter` (`double`, default `52.0`) : Zoom level in heading-up mode
    - `publish_rate` (`double`, default `15.0`) : Output frame rate (Hz)
    - `trail_max_points`, `trail_min_dist` (`400`, `0.08`) : Breadcrumb trail history cap and minimum spacing (m)
    - `goal_timeout_sec` (`double`, default `2.0`) : Hide stale waypoint route/blip after timeout (s)
    - `show_labels`, `show_props` (`bool`, default `true`) : Toggle landmark labels and Zone 2 recovery prop dots


## Contributors

- Logan Fillo (logan.fillo@gmail.com)
