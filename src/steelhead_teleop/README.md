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
    - `/motor_control` (`std_msgs/msg/UInt64`) : Packed 64-bit signal with bit 63 valid marker (`0x8000000000000000`) and eight 5-bit thruster power levels (bits `0`–`39`).


## Contributors

- Logan Fillo (logan.fillo@gmail.com)
