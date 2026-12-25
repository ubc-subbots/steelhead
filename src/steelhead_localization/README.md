# steelhead_localization

## Description

This package deals with localizing the AUV within the pool (figuring out where it is.)

## Usage

### Robot Localization

To run the robot localization node, which synthesizes odometry and IMU data in simulation, run

        ros2 launch steelhead_localization state_estimator_launch.py

For pool runs using the onboard IMU, Water Linked DVL, and MS5837 depth sensor instead of Gazebo ground-truth odometry, pass the pool config file:

        ros2 launch steelhead_localization state_estimator_launch.py config_file:=pool_state_estimator_config.yaml

## Nodes

- `state_estimator` : A standalone node which subscribes to the IMU, DVL twist (pool) or odometry (sim), and (eventually) sound localization position topics, and publishes an estimated state of the AUV, including position, velocity, and acceleration synthesizing those sensors and their data.

  ### Subscribed Topics

  - `/steelhead/drivers/imu/out` (`sensor_msgs/Imu`) : IMU data: linear acceleration and angular velocity
  - `/steelhead/drivers/dvl/twist` (`geometry_msgs/TwistWithCovarianceStamped`) : Validated bottom-track DVL linear velocity in `dvl_link` (used with `pool_state_estimator_config.yaml`)
  - `/steelhead/drivers/depth/pose` (`geometry_msgs/PoseWithCovarianceStamped`) : Lever-arm compensated MS5837 depth (Z only, `odom` frame; used with `pool_state_estimator_config.yaml`)
  - `/steelhead/state` (`nav_msgs/Odometry`) : Odometry: This is the absolute state of the robot, something we most likely won't have and is for simulation purposes only

  ### Published Topics

  - `controls/ukf/odometry/filtered` (`nav_msgs/Odometry`) : The final synthesized state of the AUV

  ### Notes

  - This node is configured with `config_file:=state_estimator_config.yaml` (simulation default) or `config_file:=pool_state_estimator_config.yaml` (pool runs).