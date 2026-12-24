#include "steelhead_controls/control_mux.hpp"

#include <chrono>
#include <cmath>
#include <functional>


namespace steelhead_controls
{


    ControlMux::ControlMux(const rclcpp::NodeOptions & options)
    : Node("control_mux", options),
      active_mode_(steelhead_interfaces::msg::ControlMode::ASSISTED),
      command_timeout_sec_(0.5),
      watchdog_rate_hz_(20.0),
      has_active_cmd_(false),
      timed_out_(false)
    {
        int initial_mode = static_cast<int>(this->declare_parameter<int>(
            "initial_mode", steelhead_interfaces::msg::ControlMode::ASSISTED));
        command_timeout_sec_ = this->declare_parameter<double>("command_timeout_sec", 0.5);
        watchdog_rate_hz_ = this->declare_parameter<double>("watchdog_rate_hz", 20.0);

        if (initial_mode < steelhead_interfaces::msg::ControlMode::MANUAL ||
            initial_mode > steelhead_interfaces::msg::ControlMode::ESTOP)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Invalid initial_mode %d; defaulting to ASSISTED (%d).",
                initial_mode,
                steelhead_interfaces::msg::ControlMode::ASSISTED);
            initial_mode = steelhead_interfaces::msg::ControlMode::ASSISTED;
        }
        active_mode_ = static_cast<uint8_t>(initial_mode);

        if (command_timeout_sec_ <= 0.0)
        {
            command_timeout_sec_ = 0.5;
        }
        if (watchdog_rate_hz_ <= 0.0)
        {
            watchdog_rate_hz_ = 20.0;
        }

        output_pub_ = this->create_publisher<geometry_msgs::msg::Wrench>(
            "input_forces", rclcpp::QoS(10));

        auto mode_qos = rclcpp::QoS(1).reliable().transient_local();
        active_mode_pub_ = this->create_publisher<steelhead_interfaces::msg::ControlMode>(
            "active_mode", mode_qos);

        mode_sub_ = this->create_subscription<steelhead_interfaces::msg::ControlMode>(
            "mode", rclcpp::QoS(10),
            std::bind(&ControlMux::modeCallback, this, std::placeholders::_1));

        manual_sub_ = this->create_subscription<geometry_msgs::msg::Wrench>(
            "manual/input_forces", rclcpp::QoS(10),
            [this](const geometry_msgs::msg::Wrench::SharedPtr msg)
            {
                wrenchCallback(msg, steelhead_interfaces::msg::ControlMode::MANUAL);
            });

        assisted_sub_ = this->create_subscription<geometry_msgs::msg::Wrench>(
            "assisted/input_forces", rclcpp::QoS(10),
            [this](const geometry_msgs::msg::Wrench::SharedPtr msg)
            {
                wrenchCallback(msg, steelhead_interfaces::msg::ControlMode::ASSISTED);
            });

        auto_sub_ = this->create_subscription<geometry_msgs::msg::Wrench>(
            "auto/input_forces", rclcpp::QoS(10),
            [this](const geometry_msgs::msg::Wrench::SharedPtr msg)
            {
                wrenchCallback(msg, steelhead_interfaces::msg::ControlMode::AUTO);
            });

        pid_sub_ = this->create_subscription<geometry_msgs::msg::Wrench>(
            "pid/input_forces", rclcpp::QoS(10),
            std::bind(&ControlMux::pidWrenchCallback, this, std::placeholders::_1));

        auto period = std::chrono::duration<double>(1.0 / watchdog_rate_hz_);
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            std::bind(&ControlMux::watchdogCallback, this));

        publishActiveMode();
        publishZeroWrench();

        RCLCPP_INFO(
            this->get_logger(),
            "ControlMux started in mode %s (timeout=%.2fs, watchdog=%.1fHz).",
            modeToString(active_mode_),
            command_timeout_sec_,
            watchdog_rate_hz_);
    }


    void ControlMux::modeCallback(const steelhead_interfaces::msg::ControlMode::SharedPtr msg)
    {
        if (msg->mode > steelhead_interfaces::msg::ControlMode::ESTOP)
        {
            RCLCPP_WARN(this->get_logger(), "Ignoring invalid control mode %u.", msg->mode);
            return;
        }

        if (msg->mode == active_mode_)
        {
            return;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Control mode switched: %s -> %s",
            modeToString(active_mode_),
            modeToString(msg->mode));

        active_mode_ = msg->mode;
        has_active_cmd_ = false;
        timed_out_ = false;

        publishZeroWrench();
        publishActiveMode();
    }


    void ControlMux::wrenchCallback(
        const geometry_msgs::msg::Wrench::SharedPtr msg,
        uint8_t source_mode)
    {
        if (source_mode != active_mode_ ||
            active_mode_ == steelhead_interfaces::msg::ControlMode::ESTOP)
        {
            return;
        }

        geometry_msgs::msg::Wrench out = *msg;
        sanitizeWrench(out);

        rclcpp::Time now = this->now();
        if (now.nanoseconds() != 0)
        {
            last_active_cmd_time_ = now;
            has_active_cmd_ = true;
        }
        timed_out_ = false;

        output_pub_->publish(out);
    }


    void ControlMux::pidWrenchCallback(const geometry_msgs::msg::Wrench::SharedPtr msg)
    {
        if (active_mode_ != steelhead_interfaces::msg::ControlMode::ASSISTED &&
            active_mode_ != steelhead_interfaces::msg::ControlMode::AUTO)
        {
            return;
        }
        wrenchCallback(msg, active_mode_);
    }


    void ControlMux::watchdogCallback()
    {
        if (active_mode_ == steelhead_interfaces::msg::ControlMode::ESTOP)
        {
            publishZeroWrench();
            return;
        }

        if (!has_active_cmd_)
        {
            return;
        }

        rclcpp::Time now = this->now();
        if (now.nanoseconds() == 0)
        {
            return;
        }

        double elapsed = (now - last_active_cmd_time_).seconds();
        if (elapsed > command_timeout_sec_)
        {
            if (!timed_out_)
            {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 2000,
                    "Active mode %s command timed out (%.2fs > %.2fs); zeroing wrench.",
                    modeToString(active_mode_),
                    elapsed,
                    command_timeout_sec_);
                timed_out_ = true;
            }
            publishZeroWrench();
        }
    }


    void ControlMux::publishZeroWrench()
    {
        geometry_msgs::msg::Wrench zero;
        output_pub_->publish(zero);
    }


    void ControlMux::publishActiveMode()
    {
        steelhead_interfaces::msg::ControlMode msg;
        msg.mode = active_mode_;
        active_mode_pub_->publish(msg);
    }


    void ControlMux::sanitizeWrench(geometry_msgs::msg::Wrench & wrench)
    {
        if (!std::isfinite(wrench.force.x))
        {
            wrench.force.x = 0.0;
        }
        if (!std::isfinite(wrench.force.y))
        {
            wrench.force.y = 0.0;
        }
        if (!std::isfinite(wrench.force.z))
        {
            wrench.force.z = 0.0;
        }
        if (!std::isfinite(wrench.torque.x))
        {
            wrench.torque.x = 0.0;
        }
        if (!std::isfinite(wrench.torque.y))
        {
            wrench.torque.y = 0.0;
        }
        if (!std::isfinite(wrench.torque.z))
        {
            wrench.torque.z = 0.0;
        }
    }


    const char * ControlMux::modeToString(uint8_t mode)
    {
        switch (mode)
        {
            case steelhead_interfaces::msg::ControlMode::MANUAL:
                return "MANUAL";
            case steelhead_interfaces::msg::ControlMode::ASSISTED:
                return "ASSISTED";
            case steelhead_interfaces::msg::ControlMode::AUTO:
                return "AUTO";
            case steelhead_interfaces::msg::ControlMode::ESTOP:
                return "ESTOP";
            default:
                return "UNKNOWN";
        }
    }


} // namespace steelhead_controls


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<steelhead_controls::ControlMux>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
