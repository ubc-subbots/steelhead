#ifndef STEELHEAD_CONTROLS__
#define STEELHEAD_CONTROLS__
#pragma once

#include <string>
#include <cmath>
#include <algorithm>
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <tf2/convert.hpp>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "geometry_msgs/msg/pose.hpp"

namespace steelhead_controls
{

class PidController : public rclcpp::Node
{
public:
    explicit PidController(const rclcpp::NodeOptions & options);

    ~PidController();

private:

    void control_loop();
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr sub_;
    rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr pub_;
    geometry_msgs::msg::Pose::SharedPtr cur_pose;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
    rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter> &parameters);

    rclcpp::Time last_pose_time_;
    bool has_last_pose_time_ = false;
    bool has_new_pose_ = false;
    rclcpp::TimerBase::SharedPtr control_loop_timer_;
    void pose_update(const geometry_msgs::msg::Pose::SharedPtr msg);
    struct PID
    {
        void load(float p, float i, float d)
        {
            Kp = p;
            Ki = i;
            Kd = d;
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

    PID pid_force_x;
    PID pid_force_y;
    PID pid_force_z;
    PID pid_roll;
    PID pid_pitch;
    PID pid_yaw;
};
}  // namespace steelhead_controls

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(steelhead_controls::PidController)

#endif
