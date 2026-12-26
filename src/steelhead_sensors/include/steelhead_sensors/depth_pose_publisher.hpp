#ifndef STEELHEAD_SENSORS__DEPTH_POSE_PUBLISHER
#define STEELHEAD_SENSORS__DEPTH_POSE_PUBLISHER

#include <array>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "steelhead_interfaces/msg/pressure_sensor.hpp"


namespace sensors
{


    /** Converts MS5837 PressureSensor readings into UKF-ready PoseWithCovarianceStamped.
     *
     * Validates finite depth bounds, applies tilt-aware lever-arm compensation from
     * depth_sensor_link to base_link using TF and IMU orientation, and publishes Z in
     * the world frame (odom, FLU: negative Z below the surface).
     */
    class DepthPosePublisher : public rclcpp::Node
    {
        public:


            /** Construct the DepthPosePublisher node and configure pubs/subs/TF. */
            DepthPosePublisher();


        private:


            /** Cache latest IMU orientation for tilt-aware lever-arm compensation.
             *
             * @param msg Incoming IMU message.
             */
            void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);


            /** Validate, lever-arm compensate, and republish a pressure reading.
             *
             * @param msg Incoming PressureSensor message.
             */
            void pressureCallback(
                const steelhead_interfaces::msg::PressureSensor::SharedPtr msg);


            /** Check whether a depth reading is finite and within configured bounds.
             *
             * @param depth Measured depth in meters (positive downward).
             * @return True if valid, false otherwise.
             */
            bool isValidDepth(double depth) const;


            /** Look up the latest orientation of base_frame_ if IMU data is fresh.
             *
             * @param now Current node timestamp.
             * @param q_out Output quaternion (world_R_base).
             * @return True if a valid fresh orientation was obtained.
             */
            bool getFreshBaseOrientation(
                const rclcpp::Time & now,
                tf2::Quaternion & q_out) const;


            /** Build a Z-only pose covariance matrix with large variance on unused axes.
             *
             * @return Row-major 6x6 covariance array.
             */
            std::array<double, 36> buildCovariance() const;


            const double UNUSED_VARIANCE = 1e6;

            std::string base_frame_;
            std::string odom_frame_;
            double depth_variance_;
            double depth_offset_;
            double min_valid_depth_;
            double max_valid_depth_;
            double imu_timeout_sec_;
            bool use_ros_time_;

            bool have_imu_;
            sensor_msgs::msg::Imu::SharedPtr latest_imu_;
            rclcpp::Time last_imu_time_;

            mutable std::string cached_depth_frame_;
            mutable bool has_cached_depth_offset_;
            mutable tf2::Vector3 cached_depth_offset_base_;
            mutable std::string cached_imu_frame_;
            mutable bool has_cached_imu_rot_;
            mutable tf2::Quaternion cached_imu_base_to_sensor_inv_;

            std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

            rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
            rclcpp::Subscription<steelhead_interfaces::msg::PressureSensor>::SharedPtr
                pressure_sub_;
            rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    };


}  // namespace sensors

#endif  // STEELHEAD_SENSORS__DEPTH_POSE_PUBLISHER
