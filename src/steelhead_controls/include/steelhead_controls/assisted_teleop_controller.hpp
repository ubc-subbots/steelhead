#ifndef STEELHEAD_CONTROLS__ASSISTED_TELEOP_CONTROLLER
#define STEELHEAD_CONTROLS__ASSISTED_TELEOP_CONTROLLER

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/wrench.hpp"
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
#include "steelhead_interfaces/msg/pressure_sensor.hpp"
#include "steelhead_interfaces/srv/set_assist_mode.hpp"


namespace steelhead_controls
{


    /** Direct cascaded pose/depth/altitude + DVL velocity controller for teleoperation.
     *
     * Publishes stabilized body-frame Wrench commands to controls/assisted/input_forces
     * (routed through control_mux to thrust_allocator) using IMU orientation, MS5837
     * pressure depth, Water Linked DVL bottom-track velocity and altitude, and optional
     * UKF odometry fallback for Gazebo simulation.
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


            /** Single-axis PID helper with clamped integral and low-pass filtered derivative. */
            struct PidAxis
            {
                double kp = 0.0;
                double ki = 0.0;
                double kd = 0.0;
                double i_max = 15.0;
                double d_filter_tau = 0.08;
                double max_d_rate = 5.0;
                double sum_error = 0.0;
                double last_error = 0.0;
                double filtered_d = 0.0;
                bool initialized = false;


                void load(double p, double i, double d, double integral_limit = 15.0)
                {
                    kp = p;
                    ki = i;
                    kd = d;
                    i_max = integral_limit;
                }


                void reset()
                {
                    sum_error = 0.0;
                    last_error = 0.0;
                    filtered_d = 0.0;
                    initialized = false;
                }


                double update(double error, double dt)
                {
                    if (!std::isfinite(error) || dt <= 0.0)
                    {
                        return 0.0;
                    }

                    if (!initialized)
                    {
                        last_error = error;
                        filtered_d = 0.0;
                        initialized = true;
                    }

                    double raw_rate = std::clamp(
                        (error - last_error) / dt, -max_d_rate, max_d_rate);
                    double alpha = dt / (d_filter_tau + dt);
                    filtered_d += alpha * (raw_rate - filtered_d);

                    sum_error += error * dt;
                    if (i_max > 0.0)
                    {
                        sum_error = std::clamp(sum_error, -i_max, i_max);
                    }

                    double out = kp * error + ki * sum_error + kd * filtered_d;
                    last_error = error;
                    return std::isfinite(out) ? out : 0.0;
                }
            };


            void loadParameters();


            void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);


            void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);


            void pressureCallback(const steelhead_interfaces::msg::PressureSensor::SharedPtr msg);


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


            void publishAssistState(
                const rclcpp::Time & stamp,
                bool dvl_valid,
                bool imu_valid,
                bool depth_valid);


            steelhead_interfaces::msg::AssistState buildAssistState(
                const rclcpp::Time & stamp,
                bool dvl_valid,
                bool imu_valid,
                bool depth_valid) const;


            bool isFresh(const rclcpp::Time & now, const rclcpp::Time & last_stamp, double timeout) const;


            bool getCurrentOrientation(
                bool ukf_fresh,
                bool imu_fresh,
                tf2::Quaternion & q_out) const;


            bool getCurrentDepth(
                bool pressure_fresh,
                bool ukf_fresh,
                bool have_orientation,
                const tf2::Quaternion & q_current,
                double & depth_out) const;


            tf2::Vector3 transformVectorToBase(
                const tf2::Vector3 & vec_in,
                const std::string & source_frame,
                bool dvl_frd_fallback) const;


            void resetAllPids();


            void latchCurrentTargets(const rclcpp::Time & now);


            static double normalizeAngle(double angle);


            static double sanitize(double value, double limit);


            const std::string DEFAULT_BASE_FRAME = "base_link";
            const std::string DEFAULT_DVL_FRAME = "dvl_link";
            const double STATE_PUBLISH_PERIOD_SEC = 0.1;

            std::string base_frame_;
            double control_rate_hz_;
            double sensor_timeout_sec_;
            double dvl_timeout_sec_;
            double cmd_timeout_sec_;
            int min_good_beams_;
            bool use_ukf_velocity_fallback_;
            double stick_deadband_;

            double min_depth_;
            double max_depth_;
            double min_altitude_;
            double max_altitude_;

            double max_vx_;
            double max_vy_;
            double max_vz_;
            double max_hold_vel_;
            double max_force_x_;
            double max_force_y_;
            double max_force_z_;
            double max_torque_x_;
            double max_torque_y_;
            double max_torque_z_;

            double kp_xy_pos_;
            double kp_z_pos_;
            double manual_force_x_scale_;
            double manual_force_y_scale_;
            double manual_force_z_scale_;
            double yaw_ff_;
            double buoyancy_ff_;

            PidAxis pid_vx_;
            PidAxis pid_vy_;
            PidAxis pid_vz_;
            PidAxis pid_z_pos_;
            PidAxis pid_roll_;
            PidAxis pid_pitch_;
            PidAxis pid_yaw_;

            uint8_t vertical_mode_;
            bool heading_lock_;
            bool position_hold_;
            bool velocity_assist_;
            uint8_t active_control_mode_;

            double target_depth_;
            double target_altitude_;
            double target_yaw_;
            double target_x_;
            double target_y_;

            bool depth_latched_;
            bool alt_latched_;
            bool heading_latched_;
            bool pos_latched_;
            bool was_xy_active_;

            bool have_odom_;
            bool have_imu_;
            bool have_pressure_;
            bool have_dvl_vel_;
            bool have_dvl_alt_;
            bool have_cmd_;
            bool have_last_loop_time_;

            nav_msgs::msg::Odometry::SharedPtr latest_odom_;
            sensor_msgs::msg::Imu::SharedPtr latest_imu_;
            steelhead_interfaces::msg::PressureSensor::SharedPtr latest_pressure_;
            tf2::Vector3 dvl_vel_body_;
            double current_altitude_;
            geometry_msgs::msg::Twist latest_cmd_;

            rclcpp::Time last_odom_time_;
            rclcpp::Time last_imu_time_;
            rclcpp::Time last_pressure_time_;
            rclcpp::Time last_dvl_vel_time_;
            rclcpp::Time last_dvl_alt_time_;
            rclcpp::Time last_cmd_time_;
            rclcpp::Time last_loop_time_;
            rclcpp::Time last_state_pub_time_;

            std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
            rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
            rclcpp::Subscription<steelhead_interfaces::msg::PressureSensor>::SharedPtr pressure_sub_;
            rclcpp::Subscription<marine_acoustic_msgs::msg::Dvl>::SharedPtr dvl_report_sub_;
            rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr dvl_twist_sub_;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
            rclcpp::Subscription<steelhead_interfaces::msg::ControlMode>::SharedPtr active_mode_sub_;

            rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr wrench_pub_;
            rclcpp::Publisher<steelhead_interfaces::msg::AssistState>::SharedPtr state_pub_;
            rclcpp::Service<steelhead_interfaces::srv::SetAssistMode>::SharedPtr set_mode_srv_;
            rclcpp::TimerBase::SharedPtr control_timer_;
    };


} // namespace steelhead_controls

#endif  //STEELHEAD_CONTROLS__ASSISTED_TELEOP_CONTROLLER
