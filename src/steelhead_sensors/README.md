# steelhead_sensors

## Description

This package contains the nodes related to gathering sensory information for the AUV.

## Usage

### Depth Sensor

To launch the depth sensor publisher, run:

    ros2 launch steelhead_sensors depth_sensor_publisher_launch.py

### IMU Sensor

To launch the IMU publisher, run:

    ros2 launch steelhead_sensors imu_publisher_launch.py

### Serial Subscriber

To launch the serial subscriber standalone, run:

    ros2 run steelhead_sensors serial_subscriber_node

### DVL Sensor

To launch the Water Linked DVL driver and twist adapter, run:

    ros2 launch steelhead_sensors dvl_publisher_launch.py parameters_file:=<DVL_PARAMS_FILE>

### Cameras

To launch the camera publishers, run:

    ros2 launch steelhead_sensors cameras_publisher_launch.py

## Nodes

- `bno085_imu_publisher` : A node that publishes orientation data from the BNO085 IMU.

  ### Published Topics
  - `/steelhead/drivers/imu/out` (`sensor_msgs/msg/Imu`) : Orientation of the IMU (and by extension Steelhead.)

  ### Notes
  - !TODO The publish topic is temporary, and should not have the steelhead/drivers namespace, which should be assigned in the launch file instead.

- `ms5837_depth_publisher` : A node that publishes depth data from the MS5837 sensor.

  ### Published Topics
  - `drivers/pressure_sensor` (`steelhead_interfaces/msg/PressureSensor`) : Contains depth, pressure and temperature.

- `waterlinked_dvl_driver` (launched as `/steelhead/drivers/dvl`) : Official Water Linked DVL lifecycle driver node from the `src/third_party/waterlinked_dvl` submodule, configured via `config/dvl.yaml`.

  ### Published Topics
  - `/steelhead/drivers/dvl/velocity_report` (`marine_acoustic_msgs/msg/Dvl`) : Bottom-track velocity and beam diagnostics in `dvl_link`.
  - `/steelhead/drivers/dvl/velocity_water_report` (`marine_acoustic_msgs/msg/Dvl`) : Water-track velocity report.
  - `/steelhead/drivers/dvl/dead_reckoning_report` (`geometry_msgs/msg/PoseWithCovarianceStamped`) : Dead reckoning pose estimate.
  - `/steelhead/drivers/dvl/odom` (`nav_msgs/msg/Odometry`) : Combined upstream odometry report.

  ### Services
  - `/steelhead/drivers/dvl/enable_acoustic` (`std_srvs/srv/SetBool`)
  - `/steelhead/drivers/dvl/enable_dark_mode` (`std_srvs/srv/SetBool`)
  - `/steelhead/drivers/dvl/enable_periodic_cycling` (`std_srvs/srv/SetBool`)
  - `/steelhead/drivers/dvl/calibrate_gyro` (`std_srvs/srv/Trigger`)
  - `/steelhead/drivers/dvl/reset_dead_reckoning` (`std_srvs/srv/Trigger`)
  - `/steelhead/drivers/dvl/trigger_ping` (`std_srvs/srv/Trigger`)

- `dvl_twist_publisher` : Validates bottom-track DVL reports (lock validity, minimum good beams, finite velocity, variance bounds) and republishes linear velocities for `robot_localization`.

  ### Subscribed Topics
  - `/steelhead/drivers/dvl/velocity_report` (`marine_acoustic_msgs/msg/Dvl`)

  ### Published Topics
  - `/steelhead/drivers/dvl/twist` (`geometry_msgs/msg/TwistWithCovarianceStamped`)

- `serial_subscriber` : A component node that writes thruster commands to the Teensy over serial.

  ### Subscribed Topics
  - `motor_control` (`std_msgs/msg/UInt64`) : Control commands to forward to the thrusters.

## Launch Files

- `cameras_publisher_launch.py`: Starts the nodes necessary to utilize the usb cameras onboard Steelhead.
- `depth_sensor_publisher_launch.py`: Starts the depth sensor publisher.
- `dvl_publisher_launch.py`: Starts and activates the Water Linked DVL lifecycle driver along with `dvl_twist_publisher`.
- `imu_publisher_launch.py`: Starts the IMU publisher.

