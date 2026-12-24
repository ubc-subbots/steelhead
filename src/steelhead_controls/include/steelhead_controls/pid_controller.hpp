#ifndef STEELHEAD_CONTROLS__PID_CONTROLLER
#define STEELHEAD_CONTROLS__PID_CONTROLLER
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/convert.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "steelhead_interfaces/msg/control_mode.hpp"
#include "steelhead_interfaces/msg/control_setpoint.hpp"

namespace steelhead_controls
{

class PidController : public rclcpp::Node
{
public:
    explicit PidController(const rclcpp::NodeOptions & options);

    ~PidController();

private:
    struct PID
    {
        void load(float p, float i, float d)
        {
            Kp = p;
            Ki = i;
            Kd = d;
        }

        void reset()
        {
            sum_error = 0.0f;
            last_error = 0.0f;
            filtered_d = 0.0f;
            initialized = false;
        }

        float Kp = 0;
        float Ki = 0;
        float Kd = 0;
        float sum_error = 0;
        float last_error = 0;
        float filtered_d = 0;
        float d_filter_tau = 0.08f;
        float max_d_rate = 5.0f;
        float i_max = 15.0f;  // integral clamp magnitude; <= 0 disables clamping
        bool initialized = false;
        float update(float error, float dt)
        {
            if (!std::isfinite(error) || dt <= 0.0f) return 0.0f;

            if (!initialized)
            {
                last_error = error;
                filtered_d = 0.0f;
                initialized = true;
            }

            float raw_rate = std::clamp((error - last_error) / dt, -max_d_rate, max_d_rate);
            float alpha = dt / (d_filter_tau + dt);
            filtered_d += alpha * (raw_rate - filtered_d);

            sum_error += error * dt;
            if (i_max > 0.0f) sum_error = std::max(-i_max, std::min(sum_error, i_max));
            float ret = Kp * error + Ki * sum_error + Kd * filtered_d;
            last_error = error;
            return std::isfinite(ret) ? ret : 0.0f;
        }
    };

    void control_loop();
    void pose_update(const geometry_msgs::msg::Pose::SharedPtr msg);
    void assisted_setpoint_update(
        const steelhead_interfaces::msg::ControlSetpoint::SharedPtr msg);
    void auto_setpoint_update(
        const steelhead_interfaces::msg::ControlSetpoint::SharedPtr msg);
    void active_mode_update(
        const steelhead_interfaces::msg::ControlMode::SharedPtr msg);

    geometry_msgs::msg::Wrench computePoseWrench(
        const geometry_msgs::msg::Pose & pose, float dt);
    geometry_msgs::msg::Wrench computeSetpointWrench(
        const steelhead_interfaces::msg::ControlSetpoint & sp, float dt);
    float computeLinearAxis(
        uint8_t mode,
        float pos_error,
        float vel_target,
        float vel_measured,
        bool vel_valid,
        float ff,
        float kp_pos,
        float max_vel,
        float max_cascaded_vel,
        PID & pos_pid,
        PID & vel_pid,
        float dt);
    void resetAllPids();
    static float clampForce(float value, float limit);

    rcl_interfaces::msg::SetParametersResult parametersCallback(
        const std::vector<rclcpp::Parameter> & parameters);

    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr sub_;
    rclcpp::Subscription<steelhead_interfaces::msg::ControlSetpoint>::SharedPtr
        assisted_setpoint_sub_;
    rclcpp::Subscription<steelhead_interfaces::msg::ControlSetpoint>::SharedPtr
        auto_setpoint_sub_;
    rclcpp::Subscription<steelhead_interfaces::msg::ControlMode>::SharedPtr
        active_mode_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr control_loop_timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
        param_callback_handle_;

    geometry_msgs::msg::Pose::SharedPtr cur_pose;
    steelhead_interfaces::msg::ControlSetpoint::SharedPtr assisted_setpoint_;
    steelhead_interfaces::msg::ControlSetpoint::SharedPtr auto_setpoint_;

    bool use_control_mode_ = false;
    uint8_t active_mode_ = steelhead_interfaces::msg::ControlMode::AUTO;
    double auto_setpoint_timeout_sec_ = 0.5;
    rclcpp::Time last_auto_setpoint_time_;
    bool has_auto_setpoint_ = false;

    uint8_t prev_x_mode_ = steelhead_interfaces::msg::ControlSetpoint::MODE_POSITION;
    uint8_t prev_y_mode_ = steelhead_interfaces::msg::ControlSetpoint::MODE_POSITION;
    uint8_t prev_z_mode_ = steelhead_interfaces::msg::ControlSetpoint::MODE_POSITION;
    uint8_t prev_yaw_mode_ = steelhead_interfaces::msg::ControlSetpoint::MODE_POSITION;

    rclcpp::Time last_pose_time_;
    bool has_last_pose_time_ = false;
    bool has_new_pose_ = false;
    bool has_new_assisted_setpoint_ = false;
    bool has_new_auto_setpoint_ = false;

    float kp_xy_pos_ = 1.2f;
    float kp_z_pos_ = 1.0f;
    float max_vx_ = 1.0f;
    float max_vy_ = 0.8f;
    float max_vz_ = 0.5f;
    float max_hold_vel_ = 0.5f;
    float max_force_x_ = 30.0f;
    float max_force_y_ = 30.0f;
    float max_force_z_ = 30.0f;
    float max_torque_x_ = 20.0f;
    float max_torque_y_ = 20.0f;
    float max_torque_z_ = 20.0f;

    PID pid_force_x;
    PID pid_force_y;
    PID pid_force_z;
    PID pid_vel_x;
    PID pid_vel_y;
    PID pid_vel_z;
    PID pid_roll;
    PID pid_pitch;
    PID pid_yaw;
};
}  // namespace steelhead_controls

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(steelhead_controls::PidController)

#endif  // STEELHEAD_CONTROLS__PID_CONTROLLER
