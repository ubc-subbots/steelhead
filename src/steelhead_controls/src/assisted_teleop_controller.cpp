#include "steelhead_controls/assisted_teleop_controller.hpp"

#include <chrono>
#include <functional>


namespace steelhead_controls
{


    AssistedTeleopController::AssistedTeleopController(const rclcpp::NodeOptions & options)
    : Node("assisted_teleop_controller", options),
      base_frame_(DEFAULT_BASE_FRAME),
      control_rate_hz_(50.0),
      sensor_timeout_sec_(0.5),
      dvl_timeout_sec_(0.5),
      cmd_timeout_sec_(0.5),
      min_good_beams_(3),
      use_ukf_velocity_fallback_(false),
      stick_deadband_(0.05),
      min_depth_(0.0),
      max_depth_(5.0),
      min_altitude_(0.25),
      max_altitude_(5.0),
      max_vx_(1.0),
      max_vy_(0.8),
      max_vz_(0.5),
      max_hold_vel_(0.5),
      max_force_x_(30.0),
      max_force_y_(30.0),
      max_force_z_(30.0),
      max_torque_x_(20.0),
      max_torque_y_(20.0),
      max_torque_z_(20.0),
      kp_xy_pos_(1.2),
      kp_z_pos_(1.0),
      manual_force_x_scale_(15.0),
      manual_force_y_scale_(15.0),
      manual_force_z_scale_(15.0),
      yaw_ff_(15.0),
      buoyancy_ff_(0.0),
      vertical_mode_(steelhead_interfaces::msg::AssistState::VERTICAL_DEPTH_LOCK),
      heading_lock_(true),
      position_hold_(true),
      velocity_assist_(true),
      active_control_mode_(steelhead_interfaces::msg::ControlMode::ASSISTED),
      target_depth_(0.0),
      target_altitude_(1.0),
      target_yaw_(0.0),
      target_x_(0.0),
      target_y_(0.0),
      depth_latched_(false),
      alt_latched_(false),
      heading_latched_(false),
      pos_latched_(false),
      was_xy_active_(false),
      have_odom_(false),
      have_imu_(false),
      have_pressure_(false),
      have_dvl_vel_(false),
      have_dvl_alt_(false),
      have_cmd_(false),
      have_last_loop_time_(false),
      dvl_vel_body_(0.0, 0.0, 0.0),
      current_altitude_(0.0)
    {
        loadParameters();

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "controls/ukf/odometry/filtered", rclcpp::QoS(10),
            std::bind(&AssistedTeleopController::odomCallback, this, std::placeholders::_1));

        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "drivers/imu/out", rclcpp::QoS(10),
            std::bind(&AssistedTeleopController::imuCallback, this, std::placeholders::_1));

        pressure_sub_ = this->create_subscription<steelhead_interfaces::msg::PressureSensor>(
            "drivers/pressure_sensor", rclcpp::QoS(10),
            std::bind(&AssistedTeleopController::pressureCallback, this, std::placeholders::_1));

        dvl_report_sub_ = this->create_subscription<marine_acoustic_msgs::msg::Dvl>(
            "drivers/dvl/velocity_report", rclcpp::QoS(10),
            std::bind(&AssistedTeleopController::dvlReportCallback, this, std::placeholders::_1));

        dvl_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
            "drivers/dvl/twist", rclcpp::QoS(10),
            std::bind(&AssistedTeleopController::dvlTwistCallback, this, std::placeholders::_1));

        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "teleop/cmd_vel", rclcpp::QoS(10),
            std::bind(&AssistedTeleopController::cmdVelCallback, this, std::placeholders::_1));

        auto mode_qos = rclcpp::QoS(1).reliable().transient_local();
        active_mode_sub_ = this->create_subscription<steelhead_interfaces::msg::ControlMode>(
            "controls/active_mode", mode_qos,
            std::bind(&AssistedTeleopController::activeModeCallback, this, std::placeholders::_1));

        wrench_pub_ = this->create_publisher<geometry_msgs::msg::Wrench>(
            "controls/assisted/input_forces", rclcpp::QoS(10));

        state_pub_ = this->create_publisher<steelhead_interfaces::msg::AssistState>(
            "controls/assisted/state", rclcpp::QoS(10));

        set_mode_srv_ = this->create_service<steelhead_interfaces::srv::SetAssistMode>(
            "controls/assisted/set_mode",
            std::bind(
                &AssistedTeleopController::setAssistModeCallback,
                this,
                std::placeholders::_1,
                std::placeholders::_2));

        double rate = control_rate_hz_ > 0.0 ? control_rate_hz_ : 50.0;
        auto period = std::chrono::duration<double>(1.0 / rate);
        control_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            std::bind(&AssistedTeleopController::controlLoop, this));

        RCLCPP_INFO(
            this->get_logger(),
            "AssistedTeleopController started (rate=%.1fHz, ukf_vel_fallback=%s, vertical=%u, heading=%s, pos_hold=%s, vel_assist=%s).",
            rate,
            use_ukf_velocity_fallback_ ? "true" : "false",
            static_cast<unsigned>(vertical_mode_),
            heading_lock_ ? "on" : "off",
            position_hold_ ? "on" : "off",
            velocity_assist_ ? "on" : "off");
    }


    void AssistedTeleopController::loadParameters()
    {
        base_frame_ = this->declare_parameter<std::string>("base_frame", DEFAULT_BASE_FRAME);
        control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 50.0);
        sensor_timeout_sec_ = this->declare_parameter<double>("sensor_timeout_sec", 0.5);
        dvl_timeout_sec_ = this->declare_parameter<double>("dvl_timeout_sec", 0.5);
        cmd_timeout_sec_ = this->declare_parameter<double>("cmd_timeout_sec", 0.5);
        min_good_beams_ = static_cast<int>(this->declare_parameter<int>("min_good_beams", 3));
        use_ukf_velocity_fallback_ =
            this->declare_parameter<bool>("use_ukf_velocity_fallback", false);
        stick_deadband_ = this->declare_parameter<double>("stick_deadband", 0.05);

        min_depth_ = this->declare_parameter<double>("min_depth", 0.0);
        max_depth_ = this->declare_parameter<double>("max_depth", 5.0);
        min_altitude_ = this->declare_parameter<double>("min_altitude", 0.25);
        max_altitude_ = this->declare_parameter<double>("max_altitude", 5.0);

        max_vx_ = this->declare_parameter<double>("max_vx", 1.0);
        max_vy_ = this->declare_parameter<double>("max_vy", 0.8);
        max_vz_ = this->declare_parameter<double>("max_vz", 0.5);
        max_hold_vel_ = this->declare_parameter<double>("max_hold_vel", 0.5);
        max_force_x_ = this->declare_parameter<double>("max_force_x", 30.0);
        max_force_y_ = this->declare_parameter<double>("max_force_y", 30.0);
        max_force_z_ = this->declare_parameter<double>("max_force_z", 30.0);
        max_torque_x_ = this->declare_parameter<double>("max_torque_x", 20.0);
        max_torque_y_ = this->declare_parameter<double>("max_torque_y", 20.0);
        max_torque_z_ = this->declare_parameter<double>("max_torque_z", 20.0);

        kp_xy_pos_ = this->declare_parameter<double>("kp_xy_pos", 1.2);
        kp_z_pos_ = this->declare_parameter<double>("kp_z_pos", 1.0);
        manual_force_x_scale_ = this->declare_parameter<double>("manual_force_x_scale", 15.0);
        manual_force_y_scale_ = this->declare_parameter<double>("manual_force_y_scale", 15.0);
        manual_force_z_scale_ = this->declare_parameter<double>("manual_force_z_scale", 15.0);
        yaw_ff_ = this->declare_parameter<double>("yaw_ff", 15.0);
        buoyancy_ff_ = this->declare_parameter<double>("buoyancy_ff", 0.0);

        pid_vx_.load(
            this->declare_parameter<double>("vx_p", 20.0),
            this->declare_parameter<double>("vx_i", 2.0),
            this->declare_parameter<double>("vx_d", 0.0),
            max_force_x_);
        pid_vy_.load(
            this->declare_parameter<double>("vy_p", 20.0),
            this->declare_parameter<double>("vy_i", 2.0),
            this->declare_parameter<double>("vy_d", 0.0),
            max_force_y_);
        pid_vz_.load(
            this->declare_parameter<double>("vz_p", 25.0),
            this->declare_parameter<double>("vz_i", 3.0),
            this->declare_parameter<double>("vz_d", 0.0),
            max_force_z_);
        pid_z_pos_.load(
            this->declare_parameter<double>("z_pos_p", 30.0),
            this->declare_parameter<double>("z_pos_i", 2.0),
            this->declare_parameter<double>("z_pos_d", 15.0),
            max_force_z_);
        pid_roll_.load(
            this->declare_parameter<double>("roll_p", 40.0),
            this->declare_parameter<double>("roll_i", 0.0),
            this->declare_parameter<double>("roll_d", 20.0),
            max_torque_x_);
        pid_pitch_.load(
            this->declare_parameter<double>("pitch_p", 40.0),
            this->declare_parameter<double>("pitch_i", 0.0),
            this->declare_parameter<double>("pitch_d", 20.0),
            max_torque_y_);
        pid_yaw_.load(
            this->declare_parameter<double>("yaw_p", 50.0),
            this->declare_parameter<double>("yaw_i", 0.0),
            this->declare_parameter<double>("yaw_d", 10.0),
            max_torque_z_);

        int init_vertical = static_cast<int>(this->declare_parameter<int>(
            "initial_vertical_mode",
            steelhead_interfaces::msg::AssistState::VERTICAL_DEPTH_LOCK));
        if (init_vertical < steelhead_interfaces::msg::AssistState::VERTICAL_MANUAL ||
            init_vertical > steelhead_interfaces::msg::AssistState::VERTICAL_ALTITUDE_LOCK)
        {
            init_vertical = steelhead_interfaces::msg::AssistState::VERTICAL_DEPTH_LOCK;
        }
        vertical_mode_ = static_cast<uint8_t>(init_vertical);
        heading_lock_ = this->declare_parameter<bool>("initial_heading_lock", true);
        position_hold_ = this->declare_parameter<bool>("initial_position_hold", true);
        velocity_assist_ = this->declare_parameter<bool>("initial_velocity_assist", true);
    }


    void AssistedTeleopController::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        latest_odom_ = msg;
        have_odom_ = true;
        last_odom_time_ = this->now();
    }


    void AssistedTeleopController::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        latest_imu_ = msg;
        have_imu_ = true;
        last_imu_time_ = this->now();
    }


    void AssistedTeleopController::pressureCallback(
        const steelhead_interfaces::msg::PressureSensor::SharedPtr msg)
    {
        if (!std::isfinite(msg->depth))
        {
            return;
        }
        latest_pressure_ = msg;
        have_pressure_ = true;
        last_pressure_time_ = this->now();
    }


    void AssistedTeleopController::dvlReportCallback(
        const marine_acoustic_msgs::msg::Dvl::SharedPtr msg)
    {
        rclcpp::Time now = this->now();
        int good_beams = static_cast<int>(msg->num_good_beams);
        std::string source_frame =
            msg->header.frame_id.empty() ? DEFAULT_DVL_FRAME : msg->header.frame_id;

        if (msg->beam_velocities_valid && good_beams >= min_good_beams_ &&
            std::isfinite(msg->velocity.x) && std::isfinite(msg->velocity.y) &&
            std::isfinite(msg->velocity.z))
        {
            tf2::Vector3 vel_dvl(msg->velocity.x, msg->velocity.y, msg->velocity.z);
            dvl_vel_body_ = transformVectorToBase(vel_dvl, source_frame, true);
            have_dvl_vel_ = true;
            last_dvl_vel_time_ = now;
        }

        if (msg->beam_ranges_valid && good_beams >= min_good_beams_ &&
            std::isfinite(msg->altitude) && msg->altitude > 0.0)
        {
            bool ukf_fresh = have_odom_ && isFresh(now, last_odom_time_, sensor_timeout_sec_);
            bool imu_fresh = have_imu_ && isFresh(now, last_imu_time_, sensor_timeout_sec_);
            double tilt_cos = 1.0;
            tf2::Quaternion q_current;
            if (getCurrentOrientation(ukf_fresh, imu_fresh, q_current))
            {
                double roll = 0.0;
                double pitch = 0.0;
                double yaw = 0.0;
                tf2::Matrix3x3(q_current).getRPY(roll, pitch, yaw);
                tilt_cos = std::max(0.2, std::cos(roll) * std::cos(pitch));
            }
            current_altitude_ = msg->altitude * tilt_cos;
            have_dvl_alt_ = true;
            last_dvl_alt_time_ = now;
        }
    }


    void AssistedTeleopController::dvlTwistCallback(
        const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg)
    {
        if (!std::isfinite(msg->twist.twist.linear.x) ||
            !std::isfinite(msg->twist.twist.linear.y) ||
            !std::isfinite(msg->twist.twist.linear.z))
        {
            return;
        }

        std::string source_frame =
            msg->header.frame_id.empty() ? DEFAULT_DVL_FRAME : msg->header.frame_id;
        tf2::Vector3 vel_dvl(
            msg->twist.twist.linear.x,
            msg->twist.twist.linear.y,
            msg->twist.twist.linear.z);
        dvl_vel_body_ = transformVectorToBase(vel_dvl, source_frame, true);
        have_dvl_vel_ = true;
        last_dvl_vel_time_ = this->now();
    }


    void AssistedTeleopController::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        latest_cmd_ = *msg;
        have_cmd_ = true;
        last_cmd_time_ = this->now();
    }


    void AssistedTeleopController::activeModeCallback(
        const steelhead_interfaces::msg::ControlMode::SharedPtr msg)
    {
        bool entering_assisted =
            (active_control_mode_ != steelhead_interfaces::msg::ControlMode::ASSISTED) &&
            (msg->mode == steelhead_interfaces::msg::ControlMode::ASSISTED);
        active_control_mode_ = msg->mode;

        if (entering_assisted)
        {
            resetAllPids();
            latchCurrentTargets(this->now());
            RCLCPP_INFO(
                this->get_logger(),
                "Entered ASSISTED mode: reset PID integrators and latched current targets.");
        }
    }


    void AssistedTeleopController::setAssistModeCallback(
        const steelhead_interfaces::srv::SetAssistMode::Request::SharedPtr request,
        steelhead_interfaces::srv::SetAssistMode::Response::SharedPtr response)
    {
        rclcpp::Time now = this->now();
        bool ukf_fresh = have_odom_ && isFresh(now, last_odom_time_, sensor_timeout_sec_);
        bool imu_fresh = have_imu_ && isFresh(now, last_imu_time_, sensor_timeout_sec_);
        bool pressure_fresh =
            have_pressure_ && isFresh(now, last_pressure_time_, sensor_timeout_sec_);
        bool dvl_vel_fresh =
            have_dvl_vel_ && isFresh(now, last_dvl_vel_time_, dvl_timeout_sec_);
        bool dvl_alt_fresh =
            have_dvl_alt_ && isFresh(now, last_dvl_alt_time_, dvl_timeout_sec_);

        tf2::Quaternion q_current;
        bool imu_valid = getCurrentOrientation(ukf_fresh, imu_fresh, q_current);
        double current_depth = 0.0;
        bool depth_valid =
            getCurrentDepth(pressure_fresh, ukf_fresh, imu_valid, q_current, current_depth);
        bool dvl_valid = dvl_vel_fresh || dvl_alt_fresh;

        if (request->vertical_mode != steelhead_interfaces::srv::SetAssistMode::Request::VERTICAL_UNCHANGED)
        {
            if (request->vertical_mode > steelhead_interfaces::srv::SetAssistMode::Request::VERTICAL_ALTITUDE_LOCK)
            {
                response->success = false;
                response->message = "Invalid vertical_mode requested.";
                response->state = buildAssistState(now, dvl_valid, imu_valid, depth_valid);
                return;
            }

            if (request->vertical_mode == steelhead_interfaces::srv::SetAssistMode::Request::VERTICAL_ALTITUDE_LOCK &&
                !dvl_alt_fresh)
            {
                response->success = false;
                response->message = "Cannot enable altitude lock: DVL altitude is not valid.";
                response->state = buildAssistState(now, dvl_valid, imu_valid, depth_valid);
                return;
            }

            if (request->vertical_mode != vertical_mode_)
            {
                vertical_mode_ = request->vertical_mode;
                pid_vz_.reset();
                pid_z_pos_.reset();
                if (vertical_mode_ == steelhead_interfaces::msg::AssistState::VERTICAL_DEPTH_LOCK)
                {
                    depth_latched_ = false;
                }
                else if (vertical_mode_ == steelhead_interfaces::msg::AssistState::VERTICAL_ALTITUDE_LOCK)
                {
                    alt_latched_ = false;
                }
            }
        }

        if (request->set_heading_lock && request->heading_lock != heading_lock_)
        {
            heading_lock_ = request->heading_lock;
            pid_yaw_.reset();
            heading_latched_ = false;
        }

        if (request->set_position_hold && request->position_hold != position_hold_)
        {
            position_hold_ = request->position_hold;
            pid_vx_.reset();
            pid_vy_.reset();
            pos_latched_ = false;
        }

        if (request->set_velocity_assist && request->velocity_assist != velocity_assist_)
        {
            velocity_assist_ = request->velocity_assist;
            pid_vx_.reset();
            pid_vy_.reset();
            pid_vz_.reset();
        }

        if (request->set_target_depth)
        {
            target_depth_ = std::clamp(
                static_cast<double>(request->target_depth), min_depth_, max_depth_);
            depth_latched_ = true;
            pid_z_pos_.reset();
            pid_vz_.reset();
        }
        else if (request->latch_current_depth && depth_valid)
        {
            target_depth_ = std::clamp(current_depth, min_depth_, max_depth_);
            depth_latched_ = true;
            pid_z_pos_.reset();
            pid_vz_.reset();
        }

        if (request->set_target_altitude)
        {
            target_altitude_ = std::clamp(
                static_cast<double>(request->target_altitude), min_altitude_, max_altitude_);
            alt_latched_ = true;
            pid_z_pos_.reset();
            pid_vz_.reset();
        }
        else if (request->latch_current_altitude && dvl_alt_fresh)
        {
            target_altitude_ = std::clamp(current_altitude_, min_altitude_, max_altitude_);
            alt_latched_ = true;
            pid_z_pos_.reset();
            pid_vz_.reset();
        }

        if (request->latch_current_heading && imu_valid)
        {
            double roll = 0.0;
            double pitch = 0.0;
            double yaw = 0.0;
            tf2::Matrix3x3(q_current).getRPY(roll, pitch, yaw);
            target_yaw_ = yaw;
            heading_latched_ = true;
            pid_yaw_.reset();
        }

        if (request->latch_current_position && ukf_fresh)
        {
            target_x_ = latest_odom_->pose.pose.position.x;
            target_y_ = latest_odom_->pose.pose.position.y;
            pos_latched_ = true;
            pid_vx_.reset();
            pid_vy_.reset();
        }

        response->success = true;
        response->message = "Assist mode updated.";
        response->state = buildAssistState(now, dvl_valid, imu_valid, depth_valid);
        state_pub_->publish(response->state);
        last_state_pub_time_ = now;
    }


    void AssistedTeleopController::controlLoop()
    {
        rclcpp::Time now = this->now();
        if (now.nanoseconds() == 0)
        {
            return;
        }

        if (!have_last_loop_time_)
        {
            last_loop_time_ = now;
            last_state_pub_time_ = now;
            have_last_loop_time_ = true;
            return;
        }

        double dt = (now - last_loop_time_).seconds();
        if (dt <= 1e-4)
        {
            return;
        }
        dt = std::min(dt, 0.25);
        last_loop_time_ = now;

        bool ukf_fresh = have_odom_ && isFresh(now, last_odom_time_, sensor_timeout_sec_);
        bool imu_fresh = have_imu_ && isFresh(now, last_imu_time_, sensor_timeout_sec_);
        bool pressure_fresh =
            have_pressure_ && isFresh(now, last_pressure_time_, sensor_timeout_sec_);
        bool dvl_vel_fresh =
            have_dvl_vel_ && isFresh(now, last_dvl_vel_time_, dvl_timeout_sec_);
        bool dvl_alt_fresh =
            have_dvl_alt_ && isFresh(now, last_dvl_alt_time_, dvl_timeout_sec_);
        bool dvl_valid = dvl_vel_fresh || dvl_alt_fresh;

        tf2::Quaternion q_current;
        bool imu_valid = getCurrentOrientation(ukf_fresh, imu_fresh, q_current);

        double current_depth = 0.0;
        bool depth_valid =
            getCurrentDepth(pressure_fresh, ukf_fresh, imu_valid, q_current, current_depth);

        bool vel_valid = false;
        double vel_x = 0.0;
        double vel_y = 0.0;
        double vel_z = 0.0;
        if (dvl_vel_fresh)
        {
            vel_valid = true;
            if (ukf_fresh)
            {
                vel_x = latest_odom_->twist.twist.linear.x;
                vel_y = latest_odom_->twist.twist.linear.y;
                vel_z = latest_odom_->twist.twist.linear.z;
            }
            else
            {
                vel_x = dvl_vel_body_.x();
                vel_y = dvl_vel_body_.y();
                vel_z = dvl_vel_body_.z();
            }
        }
        else if (use_ukf_velocity_fallback_ && ukf_fresh)
        {
            vel_valid = true;
            vel_x = latest_odom_->twist.twist.linear.x;
            vel_y = latest_odom_->twist.twist.linear.y;
            vel_z = latest_odom_->twist.twist.linear.z;
        }

        geometry_msgs::msg::Twist cmd;
        if (have_cmd_ && isFresh(now, last_cmd_time_, cmd_timeout_sec_))
        {
            cmd = latest_cmd_;
        }

        geometry_msgs::msg::Wrench wrench;

        // Attitude & Heading
        if (imu_valid)
        {
            double roll = 0.0;
            double pitch = 0.0;
            double yaw = 0.0;
            tf2::Matrix3x3(q_current).getRPY(roll, pitch, yaw);

            // Compute body-frame leveling error independently of yaw error so large
            // heading errors (e.g. 90/180 deg) do not invert roll/pitch torque signs.
            tf2::Quaternion q_level;
            q_level.setRPY(0.0, 0.0, yaw);
            tf2::Quaternion q_level_err = (q_current.inverse() * q_level).normalized();
            if (q_level_err.w() < 0.0)
            {
                q_level_err.setValue(
                    -q_level_err.x(), -q_level_err.y(), -q_level_err.z(), -q_level_err.w());
            }

            double err_roll = 0.0;
            double err_pitch = 0.0;
            double unused_yaw = 0.0;
            tf2::Matrix3x3(q_level_err).getRPY(err_roll, err_pitch, unused_yaw);

            wrench.torque.x = pid_roll_.update(err_roll, dt);
            wrench.torque.y = pid_pitch_.update(err_pitch, dt);

            if (heading_lock_)
            {
                if (!heading_latched_)
                {
                    target_yaw_ = yaw;
                    heading_latched_ = true;
                }
                if (std::fabs(cmd.angular.z) > stick_deadband_)
                {
                    target_yaw_ = normalizeAngle(target_yaw_ + cmd.angular.z * dt);
                }

                double err_yaw = normalizeAngle(target_yaw_ - yaw);
                wrench.torque.z = pid_yaw_.update(err_yaw, dt);
            }
            else
            {
                target_yaw_ = yaw;
                heading_latched_ = true;
                wrench.torque.z = yaw_ff_ * cmd.angular.z;
            }
        }
        else
        {
            wrench.torque.z = yaw_ff_ * cmd.angular.z;
        }

        // Automatic DVL altitude dropout fallback
        bool state_changed = false;
        if (vertical_mode_ == steelhead_interfaces::msg::AssistState::VERTICAL_ALTITUDE_LOCK &&
            !dvl_alt_fresh)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "DVL altitude lock lost; falling back from altitude lock.");
            if (depth_valid)
            {
                vertical_mode_ = steelhead_interfaces::msg::AssistState::VERTICAL_DEPTH_LOCK;
                target_depth_ = std::clamp(current_depth, min_depth_, max_depth_);
                depth_latched_ = true;
            }
            else
            {
                vertical_mode_ = steelhead_interfaces::msg::AssistState::VERTICAL_MANUAL;
            }
            pid_vz_.reset();
            pid_z_pos_.reset();
            state_changed = true;
        }

        // Vertical axis (Heave)
        if (vertical_mode_ == steelhead_interfaces::msg::AssistState::VERTICAL_DEPTH_LOCK &&
            depth_valid)
        {
            if (!depth_latched_)
            {
                target_depth_ = std::clamp(current_depth, min_depth_, max_depth_);
                depth_latched_ = true;
            }
            if (std::fabs(cmd.linear.z) > stick_deadband_)
            {
                target_depth_ = std::clamp(
                    target_depth_ - cmd.linear.z * dt, min_depth_, max_depth_);
            }
            double depth_err_up = current_depth - target_depth_;
            if (vel_valid)
            {
                double vz_des = std::clamp(
                    kp_z_pos_ * depth_err_up + cmd.linear.z, -max_vz_, max_vz_);
                wrench.force.z = pid_vz_.update(vz_des - vel_z, dt) + buoyancy_ff_;
            }
            else
            {
                wrench.force.z = pid_z_pos_.update(depth_err_up, dt) + buoyancy_ff_;
            }
        }
        else if (
            vertical_mode_ == steelhead_interfaces::msg::AssistState::VERTICAL_ALTITUDE_LOCK &&
            dvl_alt_fresh)
        {
            if (!alt_latched_)
            {
                target_altitude_ = std::clamp(current_altitude_, min_altitude_, max_altitude_);
                alt_latched_ = true;
            }
            if (std::fabs(cmd.linear.z) > stick_deadband_)
            {
                target_altitude_ = std::clamp(
                    target_altitude_ + cmd.linear.z * dt, min_altitude_, max_altitude_);
            }
            double alt_err_up = target_altitude_ - current_altitude_;
            if (vel_valid)
            {
                double vz_des = std::clamp(
                    kp_z_pos_ * alt_err_up + cmd.linear.z, -max_vz_, max_vz_);
                wrench.force.z = pid_vz_.update(vz_des - vel_z, dt) + buoyancy_ff_;
            }
            else
            {
                wrench.force.z = pid_z_pos_.update(alt_err_up, dt) + buoyancy_ff_;
            }
        }
        else
        {
            if (depth_valid)
            {
                target_depth_ = std::clamp(current_depth, min_depth_, max_depth_);
            }
            if (dvl_alt_fresh)
            {
                target_altitude_ = std::clamp(current_altitude_, min_altitude_, max_altitude_);
            }
            if (velocity_assist_ && vel_valid)
            {
                double vz_des = std::clamp(cmd.linear.z, -max_vz_, max_vz_);
                wrench.force.z = pid_vz_.update(vz_des - vel_z, dt) + buoyancy_ff_;
            }
            else
            {
                wrench.force.z = manual_force_z_scale_ * cmd.linear.z + buoyancy_ff_;
            }
        }

        // Horizontal axes (Surge X & Sway Y)
        bool xy_active = std::hypot(cmd.linear.x, cmd.linear.y) > stick_deadband_;
        if (position_hold_ && !xy_active && ukf_fresh && vel_valid)
        {
            double odom_x = latest_odom_->pose.pose.position.x;
            double odom_y = latest_odom_->pose.pose.position.y;
            if (!pos_latched_ || was_xy_active_)
            {
                target_x_ = odom_x;
                target_y_ = odom_y;
                pos_latched_ = true;
            }

            tf2::Vector3 err_world(target_x_ - odom_x, target_y_ - odom_y, 0.0);
            tf2::Vector3 err_body = imu_valid ? tf2::quatRotate(q_current.inverse(), err_world) : err_world;
            double vx_des = std::clamp(kp_xy_pos_ * err_body.x(), -max_hold_vel_, max_hold_vel_);
            double vy_des = std::clamp(kp_xy_pos_ * err_body.y(), -max_hold_vel_, max_hold_vel_);
            wrench.force.x = pid_vx_.update(vx_des - vel_x, dt);
            wrench.force.y = pid_vy_.update(vy_des - vel_y, dt);
        }
        else if (velocity_assist_ && vel_valid)
        {
            if (ukf_fresh)
            {
                target_x_ = latest_odom_->pose.pose.position.x;
                target_y_ = latest_odom_->pose.pose.position.y;
                pos_latched_ = true;
            }
            double vx_des = std::clamp(cmd.linear.x, -max_vx_, max_vx_);
            double vy_des = std::clamp(cmd.linear.y, -max_vy_, max_vy_);
            wrench.force.x = pid_vx_.update(vx_des - vel_x, dt);
            wrench.force.y = pid_vy_.update(vy_des - vel_y, dt);
        }
        else
        {
            wrench.force.x = manual_force_x_scale_ * cmd.linear.x;
            wrench.force.y = manual_force_y_scale_ * cmd.linear.y;
        }
        was_xy_active_ = xy_active;

        wrench.force.x = sanitize(wrench.force.x, max_force_x_);
        wrench.force.y = sanitize(wrench.force.y, max_force_y_);
        wrench.force.z = sanitize(wrench.force.z, max_force_z_);
        wrench.torque.x = sanitize(wrench.torque.x, max_torque_x_);
        wrench.torque.y = sanitize(wrench.torque.y, max_torque_y_);
        wrench.torque.z = sanitize(wrench.torque.z, max_torque_z_);

        wrench_pub_->publish(wrench);

        if (state_changed || (now - last_state_pub_time_).seconds() >= STATE_PUBLISH_PERIOD_SEC)
        {
            publishAssistState(now, dvl_valid, imu_valid, depth_valid);
            last_state_pub_time_ = now;
        }
    }


    void AssistedTeleopController::publishAssistState(
        const rclcpp::Time & stamp,
        bool dvl_valid,
        bool imu_valid,
        bool depth_valid)
    {
        state_pub_->publish(buildAssistState(stamp, dvl_valid, imu_valid, depth_valid));
    }


    steelhead_interfaces::msg::AssistState AssistedTeleopController::buildAssistState(
        const rclcpp::Time & stamp,
        bool dvl_valid,
        bool imu_valid,
        bool depth_valid) const
    {
        steelhead_interfaces::msg::AssistState msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = base_frame_;
        msg.vertical_mode = vertical_mode_;
        msg.heading_lock = heading_lock_;
        msg.position_hold = position_hold_;
        msg.velocity_assist = velocity_assist_;
        msg.target_depth = static_cast<float>(target_depth_);
        msg.target_altitude = static_cast<float>(target_altitude_);
        msg.target_yaw = static_cast<float>(target_yaw_);
        msg.target_x = static_cast<float>(target_x_);
        msg.target_y = static_cast<float>(target_y_);
        msg.dvl_valid = dvl_valid;
        msg.imu_valid = imu_valid;
        msg.depth_valid = depth_valid;
        return msg;
    }


    bool AssistedTeleopController::isFresh(
        const rclcpp::Time & now,
        const rclcpp::Time & last_stamp,
        double timeout) const
    {
        if (now.nanoseconds() == 0 || last_stamp.nanoseconds() == 0)
        {
            return false;
        }
        double age = (now - last_stamp).seconds();
        return age >= 0.0 && age <= timeout;
    }


    bool AssistedTeleopController::getCurrentOrientation(
        bool ukf_fresh,
        bool imu_fresh,
        tf2::Quaternion & q_out) const
    {
        if (ukf_fresh && latest_odom_)
        {
            tf2::Quaternion q(
                latest_odom_->pose.pose.orientation.x,
                latest_odom_->pose.pose.orientation.y,
                latest_odom_->pose.pose.orientation.z,
                latest_odom_->pose.pose.orientation.w);
            if (q.length2() > 1e-12)
            {
                q_out = q.normalized();
                return true;
            }
        }

        if (imu_fresh && latest_imu_)
        {
            tf2::Quaternion q_sensor(
                latest_imu_->orientation.x,
                latest_imu_->orientation.y,
                latest_imu_->orientation.z,
                latest_imu_->orientation.w);
            if (q_sensor.length2() < 1e-12)
            {
                return false;
            }
            q_sensor.normalize();
            q_out = q_sensor;

            std::string imu_tf_err;
            if (!latest_imu_->header.frame_id.empty() &&
                latest_imu_->header.frame_id != base_frame_ &&
                tf_buffer_->canTransform(
                    base_frame_, latest_imu_->header.frame_id, tf2::TimePointZero, &imu_tf_err))
            {
                try
                {
                    auto tf = tf_buffer_->lookupTransform(
                        base_frame_, latest_imu_->header.frame_id, tf2::TimePointZero);
                    tf2::Quaternion q_base_sensor(
                        tf.transform.rotation.x,
                        tf.transform.rotation.y,
                        tf.transform.rotation.z,
                        tf.transform.rotation.w);
                    if (q_base_sensor.length2() > 1e-12)
                    {
                        q_out = (q_sensor * q_base_sensor.normalized().inverse()).normalized();
                    }
                }
                catch (const tf2::TransformException & ex)
                {
                    RCLCPP_WARN_ONCE(
                        this->get_logger(),
                        "Could not transform IMU orientation to %s: %s",
                        base_frame_.c_str(),
                        ex.what());
                }
            }
            return true;
        }

        return false;
    }


    bool AssistedTeleopController::getCurrentDepth(
        bool pressure_fresh,
        bool ukf_fresh,
        bool have_orientation,
        const tf2::Quaternion & q_current,
        double & depth_out) const
    {
        if (pressure_fresh && latest_pressure_)
        {
            depth_out = static_cast<double>(latest_pressure_->depth);
            std::string depth_tf_err;
            if (have_orientation &&
                !latest_pressure_->header.frame_id.empty() &&
                latest_pressure_->header.frame_id != base_frame_ &&
                tf_buffer_->canTransform(
                    base_frame_,
                    latest_pressure_->header.frame_id,
                    tf2::TimePointZero,
                    &depth_tf_err))
            {
                try
                {
                    auto tf = tf_buffer_->lookupTransform(
                        base_frame_, latest_pressure_->header.frame_id, tf2::TimePointZero);
                    tf2::Vector3 sensor_offset_base(
                        tf.transform.translation.x,
                        tf.transform.translation.y,
                        tf.transform.translation.z);
                    tf2::Vector3 sensor_offset_world = tf2::quatRotate(q_current, sensor_offset_base);
                    depth_out += sensor_offset_world.z();
                }
                catch (const tf2::TransformException & ex)
                {
                    RCLCPP_WARN_ONCE(
                        this->get_logger(),
                        "Could not transform depth sensor offset: %s",
                        ex.what());
                }
            }
            return std::isfinite(depth_out);
        }

        if (ukf_fresh && latest_odom_)
        {
            depth_out = -latest_odom_->pose.pose.position.z;
            return std::isfinite(depth_out);
        }

        return false;
    }


    tf2::Vector3 AssistedTeleopController::transformVectorToBase(
        const tf2::Vector3 & vec_in,
        const std::string & source_frame,
        bool dvl_frd_fallback) const
    {
        if (source_frame.empty() || source_frame == base_frame_)
        {
            return vec_in;
        }

        std::string tf_err;
        if (tf_buffer_->canTransform(base_frame_, source_frame, tf2::TimePointZero, &tf_err))
        {
            try
            {
                auto tf = tf_buffer_->lookupTransform(
                    base_frame_, source_frame, tf2::TimePointZero);
                tf2::Quaternion q(
                    tf.transform.rotation.x,
                    tf.transform.rotation.y,
                    tf.transform.rotation.z,
                    tf.transform.rotation.w);
                if (q.length2() > 1e-12)
                {
                    return tf2::quatRotate(q.normalized(), vec_in);
                }
            }
            catch (const tf2::TransformException & ex)
            {
                RCLCPP_WARN_ONCE(
                    this->get_logger(),
                    "Failed transforming vector from %s to %s: %s",
                    source_frame.c_str(),
                    base_frame_.c_str(),
                    ex.what());
            }
        }

        if (dvl_frd_fallback)
        {
            RCLCPP_WARN_ONCE(
                this->get_logger(),
                "TF %s -> %s unavailable (%s); using static FRD->FLU fallback (x, -y, -z).",
                source_frame.c_str(),
                base_frame_.c_str(),
                tf_err.c_str());
            return tf2::Vector3(vec_in.x(), -vec_in.y(), -vec_in.z());
        }

        return vec_in;
    }


    void AssistedTeleopController::resetAllPids()
    {
        pid_vx_.reset();
        pid_vy_.reset();
        pid_vz_.reset();
        pid_z_pos_.reset();
        pid_roll_.reset();
        pid_pitch_.reset();
        pid_yaw_.reset();
    }


    void AssistedTeleopController::latchCurrentTargets(const rclcpp::Time & now)
    {
        depth_latched_ = false;
        alt_latched_ = false;
        heading_latched_ = false;
        pos_latched_ = false;
        was_xy_active_ = false;

        bool ukf_fresh = have_odom_ && isFresh(now, last_odom_time_, sensor_timeout_sec_);
        bool imu_fresh = have_imu_ && isFresh(now, last_imu_time_, sensor_timeout_sec_);
        bool pressure_fresh =
            have_pressure_ && isFresh(now, last_pressure_time_, sensor_timeout_sec_);
        bool dvl_alt_fresh =
            have_dvl_alt_ && isFresh(now, last_dvl_alt_time_, dvl_timeout_sec_);

        tf2::Quaternion q_current;
        bool imu_valid = getCurrentOrientation(ukf_fresh, imu_fresh, q_current);
        if (imu_valid)
        {
            double roll = 0.0;
            double pitch = 0.0;
            double yaw = 0.0;
            tf2::Matrix3x3(q_current).getRPY(roll, pitch, yaw);
            target_yaw_ = yaw;
            heading_latched_ = true;
        }

        double current_depth = 0.0;
        if (getCurrentDepth(pressure_fresh, ukf_fresh, imu_valid, q_current, current_depth))
        {
            target_depth_ = std::clamp(current_depth, min_depth_, max_depth_);
            depth_latched_ = true;
        }

        if (dvl_alt_fresh)
        {
            target_altitude_ = std::clamp(current_altitude_, min_altitude_, max_altitude_);
            alt_latched_ = true;
        }

        if (ukf_fresh && latest_odom_)
        {
            target_x_ = latest_odom_->pose.pose.position.x;
            target_y_ = latest_odom_->pose.pose.position.y;
            pos_latched_ = true;
        }
    }


    double AssistedTeleopController::normalizeAngle(double angle)
    {
        return std::atan2(std::sin(angle), std::cos(angle));
    }


    double AssistedTeleopController::sanitize(double value, double limit)
    {
        if (!std::isfinite(value))
        {
            return 0.0;
        }
        return std::clamp(value, -limit, limit);
    }


} // namespace steelhead_controls


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<steelhead_controls::AssistedTeleopController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
