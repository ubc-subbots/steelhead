# steelhead_interfaces
## Description

This package is for adding custom interface functionality such as custom messages, actions, and services. Any new interface must follow the ROS2 conventions given [here](https://index.ros.org/doc/ros2/Concepts/About-ROS-Interfaces/).

## Usage

This package provides no executables. See ROS2 tutorials (such as [this](https://index.ros.org/doc/ros2/Tutorials/Single-Package-Define-And-Use-Interface/#id6)) for how to use custom messages. Below provides a brief description of each interface in this package.
### Messages
- `DetectionBox` Message used for a detection box in an object recognition system
- `DetectionBoxArray` Message used to represent an array of detection boxes
- `Waypoint` Message used to represent a waypoint
- `TrajectoryType` Message used for trajectory generator mode selection
- `ObjectOffset` Message used to represent an object's position relative to the AUV
- `Float` Message wrapping a single 32-bit float value
- `PressureSensor` Message that holds pressure, depth and temperature, most likely implemented by the MS5837 pressure sensor
- `HoverAdjustment` Message used for the hover_at_depth node that dictates the force override and type.
- `ControlMode` Message representing the active control arbitration mode (`MANUAL`, `ASSISTED`, `AUTO`, `ESTOP`).
- `ControlSetpoint` Message carrying per-axis control modes (`MODE_DIRECT`, `MODE_POSITION`, `MODE_VELOCITY`, `MODE_CASCADED`), pose error, velocity target/measurement, and feedforward wrench for the unified `pid_controller`.
- `AssistState` Message publishing active assisted navigation locks, target setpoints, and sensor validity flags.
### Services
- `ObjectDetection` Service used to detect objects in a given image
- `ActuatorsCommand` Service used to control actuators (claw, torpedo, etc.)
- `SetAssistMode` Service used to toggle assisted navigation locks and latch or set depth, altitude, heading, and position targets.

## Contributors

- Logan Fillo (logan.fillo@gmail.com)
- Jared Chan (jaredchan42@gmail.com)
