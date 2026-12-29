#ifndef STEELHEAD_CONTROLS__ASSISTED_TELEOP_CONTROLLER
#define STEELHEAD_CONTROLS__ASSISTED_TELEOP_CONTROLLER

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "marine_acoustic_msgs/msg/dvl.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "steelhead_interfaces/msg/assist_state.hpp"
#include "steelhead_interfaces/msg/control_mode.hpp"
#include "steelhead_interfaces/msg/control_setpoint.hpp"
#include "steelhead_interfaces/srv/set_assist_mode.hpp"


namespace steelhead_controls
{


    /** Generates ControlSetpoint commands for assisted teleoperation.
     *
     * Manages depth lock (from depth_pose_publisher), altitude lock (Water Linked DVL
     * with automatic dropout fallback), heading lock (IMU), velocity assist (from
     * covariance-filtered DVL twist), and XY station-keeping. Publishes setpoints
     * to controls/assisted/setpoint so the unified pid_controller owns all PID loops.
     */
    class AssistedTeleopController : public rclcpp::Node
    {
        public:


            /** Construct the AssistedTeleopController node and load parameters.
             *
             * @param options ROS 2 node options.
             */
            explicit AssistedTeleopController(
                const rclcpp::NodeOptions & options = rclcpp::NodeOptions());


        private:


            struct SensorSnapshot
            {
                bool ukf_fresh = false;
                bool imu_fresh = false;
                bool depth_pose_fresh = false;
                bool dvl_vel_fresh = false;
                bool dvl_alt_fresh = false;
                bool dvl_valid = false;
                bool imu_valid = false;
                bool depth_valid = false;
                bool vel_valid = false;
                tf2::Quaternion q_current;
                double current_depth = 0.0;
                double vel_x = 0.0;
                double vel_y = 0.0;
                double vel_z = 0.0;
            };


            void loadParameters();


            void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);


            void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);


            void depthPoseCallback(
                const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);


            void dvlReportCallback(const marine_acoustic_msgs::msg::Dvl::SharedPtr msg);


            void dvlTwistCallback(
                const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg);


            void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);


            void activeModeCallback(
                const steelhead_interfaces::msg::ControlMode::SharedPtr msg);


            void setAssistModeCallback(
                const steelhead_interfaces::srv::SetAssistMode::Request::SharedPtr request,
                steelhead_interfaces::srv::SetAssistMode::Response::SharedPtr response);


            void controlLoop();


            SensorSnapshot sampleSensors(const rclcpp::Time & now) const;


            void populateAttitudeSetpoint(
                const SensorSnapshot & sensors,
                const geometry_msgs::msg::Twist & cmd,
                double dt,
                steelhead_interfaces::msg::ControlSetpoint & sp);


            bool populateVerticalSetpoint(
                const SensorSnapshot & sensors,
                const geometry_msgs::msg::Twist & cmd,
                double dt,
                steelhead_interfaces::msg::ControlSetpoint & sp);


            void populateHorizontalSetpoint(
                const SensorSnapshot & sensors,
                const geometry_msgs::msg::Twist & cmd,
                steelhead_interfaces::msg::ControlSetpoint & sp);


            steelhead_interfaces::msg::AssistState buildAssistState(
                const rclcpp::Time & stamp,
                bool dvl_valid,
                bool imu_valid,
                bool depth_valid) const;


            bool isFresh(
                const rclcpp::Time & now,
                const rclcpp::Time & last_stamp,
                double timeout) const;


            bool getCurrentOrientation(
                bool ukf_fresh,
                bool imu_fresh,
                tf2::Quaternion & q_out) const;


            bool getCurrentDepth(
                bool depth_pose_fresh,
                bool ukf_fresh,
                double & depth_out) const;


            tf2::Vector3 transformVectorToBase(
                const tf2::Vector3 & vec_in,
                const std::string & source_frame,
                bool dvl_frd_fallback) const;


            void latchCurrentTargets(const rclcpp::Time & now);


            static bool isValidQuaternion(const tf2::Quaternion & q);


            static double normalizeAngle(double angle);


            const std::string DEFAULT_BASE_FRAME = "base_link";
            const std::string DEFAULT_DVL_FRAME = "dvl_link";
            const double STATE_PUBLISH_PERIOD_SEC = 0.1;
            static constexpr double MAX_VERTICAL_TARGET_LEAD = 0.3;

            std::string base_frame_;
            double control_rate_hz_;
            double sensor_timeout_sec_;
            double dvl_timeout_sec_;
            double cmd_timeout_sec_;
            int min_good_beams_;
            bool use_sim_;
            double stick_deadband_;
            double pos_hold_settle_speed_;

            double min_depth_;
            double max_depth_;
            double min_altitude_;
            double max_altitude_;

            double manual_force_x_scale_;
            double manual_force_y_scale_;
            double manual_force_z_scale_;
            double yaw_ff_;
            double buoyancy_ff_;

            uint8_t vertical_mode_;
            bool heading_lock_;
            bool position_hold_;
            bool velocity_assist_;
            uint8_t active_control_mode_;
            bool pending_reset_;

            double target_depth_;
            double target_altitude_;
            double target_yaw_;
            double target_x_;
            double target_y_;

            bool depth_latched_;
            bool alt_latched_;
            bool heading_latched_;
            bool pos_latched_;

            bool have_odom_;
            bool have_imu_;
            bool have_depth_pose_;
            bool have_dvl_vel_;
            bool have_dvl_alt_;
            bool have_cmd_;
            bool have_last_loop_time_;

            nav_msgs::msg::Odometry::SharedPtr latest_odom_;
            sensor_msgs::msg::Imu::SharedPtr latest_imu_;
            geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr latest_depth_pose_;
            tf2::Vector3 dvl_vel_body_;
            double current_altitude_;
            geometry_msgs::msg::Twist latest_cmd_;

            rclcpp::Time last_odom_time_;
            rclcpp::Time last_imu_time_;
            rclcpp::Time last_depth_pose_time_;
            rclcpp::Time last_dvl_vel_time_;
            rclcpp::Time last_dvl_alt_time_;
            rclcpp::Time last_cmd_time_;
            rclcpp::Time last_loop_time_;
            rclcpp::Time last_state_pub_time_;

            mutable std::string cached_imu_frame_;
            mutable bool has_cached_imu_rot_;
            mutable tf2::Quaternion cached_imu_base_to_sensor_inv_;
            mutable std::string cached_dvl_frame_;
            mutable bool has_cached_dvl_rot_;
            mutable tf2::Quaternion cached_dvl_to_base_rot_;

            std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
            rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
            rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
                depth_pose_sub_;
            rclcpp::Subscription<marine_acoustic_msgs::msg::Dvl>::SharedPtr dvl_report_sub_;
            rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr
                dvl_twist_sub_;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
            rclcpp::Subscription<steelhead_interfaces::msg::ControlMode>::SharedPtr
                active_mode_sub_;

            rclcpp::Publisher<steelhead_interfaces::msg::ControlSetpoint>::SharedPtr
                setpoint_pub_;
            rclcpp::Publisher<steelhead_interfaces::msg::AssistState>::SharedPtr state_pub_;
            rclcpp::Service<steelhead_interfaces::srv::SetAssistMode>::SharedPtr set_mode_srv_;
            rclcpp::TimerBase::SharedPtr control_timer_;
    };


} // namespace steelhead_controls

#endif  //STEELHEAD_CONTROLS__ASSISTED_TELEOP_CONTROLLER
