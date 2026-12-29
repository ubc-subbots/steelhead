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
      use_sim_(false),
      stick_deadband_(0.05),
      pos_hold_settle_speed_(0.05),
      min_depth_(0.0),
      max_depth_(5.0),
      min_altitude_(0.25),
      max_altitude_(5.0),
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
      pending_reset_(false),
      target_depth_(0.0),
      target_altitude_(1.0),
      target_yaw_(0.0),
      target_x_(0.0),
      target_y_(0.0),
      depth_latched_(false),
      alt_latched_(false),
      heading_latched_(false),
      pos_latched_(false),
      have_odom_(false),
      have_imu_(false),
      have_depth_pose_(false),
      have_dvl_vel_(false),
      have_dvl_alt_(false),
      have_cmd_(false),
      have_last_loop_time_(false),
      dvl_vel_body_(0.0, 0.0, 0.0),
      current_altitude_(0.0),
      has_cached_imu_rot_(false),
      cached_imu_base_to_sensor_inv_(0.0, 0.0, 0.0, 1.0),
      has_cached_dvl_rot_(false),
      cached_dvl_to_base_rot_(0.0, 0.0, 0.0, 1.0)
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

        depth_pose_sub_ =
            this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "drivers/depth/pose", rclcpp::QoS(10),
                std::bind(
                    &AssistedTeleopController::depthPoseCallback,
                    this,
                    std::placeholders::_1));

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

        setpoint_pub_ = this->create_publisher<steelhead_interfaces::msg::ControlSetpoint>(
            "controls/assisted/setpoint", rclcpp::QoS(10));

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
            "AssistedTeleopController started (rate=%.1fHz, use_sim=%s, vertical=%u, heading=%s, pos_hold=%s, vel_assist=%s).",
            rate,
            use_sim_ ? "true" : "false",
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
        use_sim_ =
            this->declare_parameter<bool>("use_sim", false);
        stick_deadband_ = this->declare_parameter<double>("stick_deadband", 0.05);
        pos_hold_settle_speed_ =
            this->declare_parameter<double>("pos_hold_settle_speed", 0.05);
        if (pos_hold_settle_speed_ < 0.0)
        {
            pos_hold_settle_speed_ = 0.05;
        }

        min_depth_ = this->declare_parameter<double>("min_depth", 0.0);
        max_depth_ = this->declare_parameter<double>("max_depth", 5.0);
        min_altitude_ = this->declare_parameter<double>("min_altitude", 0.25);
        max_altitude_ = this->declare_parameter<double>("max_altitude", 5.0);

        manual_force_x_scale_ = this->declare_parameter<double>("manual_force_x_scale", 15.0);
        manual_force_y_scale_ = this->declare_parameter<double>("manual_force_y_scale", 15.0);
        manual_force_z_scale_ = this->declare_parameter<double>("manual_force_z_scale", 15.0);
        yaw_ff_ = this->declare_parameter<double>("yaw_ff", 15.0);
        buoyancy_ff_ = this->declare_parameter<double>("buoyancy_ff", 0.0);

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
        tf2::Quaternion q(
            msg->orientation.x,
            msg->orientation.y,
            msg->orientation.z,
            msg->orientation.w);
        if (!isValidQuaternion(q))
        {
            return;
        }
        latest_imu_ = msg;
        have_imu_ = true;
        last_imu_time_ = this->now();
    }


    void AssistedTeleopController::depthPoseCallback(
        const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        if (!std::isfinite(msg->pose.pose.position.z))
        {
            return;
        }
        latest_depth_pose_ = msg;
        have_depth_pose_ = true;
        last_depth_pose_time_ = this->now();
    }


    void AssistedTeleopController::dvlReportCallback(
        const marine_acoustic_msgs::msg::Dvl::SharedPtr msg)
    {
        rclcpp::Time now = this->now();
        int good_beams = static_cast<int>(msg->num_good_beams);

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
            pending_reset_ = true;
            latchCurrentTargets(this->now());
            RCLCPP_INFO(
                this->get_logger(),
                "Entered ASSISTED mode: scheduling PID reset and latching current targets.");
        }
    }


    void AssistedTeleopController::setAssistModeCallback(
        const steelhead_interfaces::srv::SetAssistMode::Request::SharedPtr request,
        steelhead_interfaces::srv::SetAssistMode::Response::SharedPtr response)
    {
        rclcpp::Time now = this->now();
        SensorSnapshot sensors = sampleSensors(now);

        if (request->vertical_mode != steelhead_interfaces::srv::SetAssistMode::Request::VERTICAL_UNCHANGED)
        {
            if (request->vertical_mode > steelhead_interfaces::srv::SetAssistMode::Request::VERTICAL_ALTITUDE_LOCK)
            {
                response->success = false;
                response->message = "Invalid vertical_mode requested.";
                response->state = buildAssistState(
                    now, sensors.dvl_valid, sensors.imu_valid, sensors.depth_valid);
                return;
            }

            if (request->vertical_mode == steelhead_interfaces::srv::SetAssistMode::Request::VERTICAL_ALTITUDE_LOCK &&
                !sensors.dvl_alt_fresh)
            {
                response->success = false;
                response->message = "Cannot enable altitude lock: DVL altitude is not valid.";
                response->state = buildAssistState(
                    now, sensors.dvl_valid, sensors.imu_valid, sensors.depth_valid);
                return;
            }

            if (request->vertical_mode != vertical_mode_)
            {
                vertical_mode_ = request->vertical_mode;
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
            heading_latched_ = false;
        }

        if (request->set_position_hold && request->position_hold != position_hold_)
        {
            position_hold_ = request->position_hold;
            pos_latched_ = false;
        }

        if (request->set_velocity_assist && request->velocity_assist != velocity_assist_)
        {
            velocity_assist_ = request->velocity_assist;
        }

        if (request->set_target_depth)
        {
            target_depth_ = std::clamp(
                static_cast<double>(request->target_depth), min_depth_, max_depth_);
            depth_latched_ = true;
        }
        else if (request->latch_current_depth && sensors.depth_valid)
        {
            target_depth_ = std::clamp(sensors.current_depth, min_depth_, max_depth_);
            depth_latched_ = true;
        }

        if (request->set_target_altitude)
        {
            target_altitude_ = std::clamp(
                static_cast<double>(request->target_altitude), min_altitude_, max_altitude_);
            alt_latched_ = true;
        }
        else if (request->latch_current_altitude && sensors.dvl_alt_fresh)
        {
            target_altitude_ = std::clamp(current_altitude_, min_altitude_, max_altitude_);
            alt_latched_ = true;
        }

        if (request->latch_current_heading && sensors.imu_valid)
        {
            double roll = 0.0;
            double pitch = 0.0;
            double yaw = 0.0;
            tf2::Matrix3x3(sensors.q_current).getRPY(roll, pitch, yaw);
            target_yaw_ = yaw;
            heading_latched_ = true;
        }

        if (request->latch_current_position && sensors.ukf_fresh)
        {
            target_x_ = latest_odom_->pose.pose.position.x;
            target_y_ = latest_odom_->pose.pose.position.y;
            pos_latched_ = true;
        }

        response->success = true;
        response->message = "Assist mode updated.";
        response->state = buildAssistState(
            now, sensors.dvl_valid, sensors.imu_valid, sensors.depth_valid);
        state_pub_->publish(response->state);
        last_state_pub_time_ = now;
    }


    void AssistedTeleopController::controlLoop()
    {
        using Setpoint = steelhead_interfaces::msg::ControlSetpoint;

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

        SensorSnapshot sensors = sampleSensors(now);
        bool state_changed = false;

        if (active_control_mode_ == steelhead_interfaces::msg::ControlMode::ASSISTED)
        {
            geometry_msgs::msg::Twist cmd;
            if (have_cmd_ && isFresh(now, last_cmd_time_, cmd_timeout_sec_))
            {
                cmd = latest_cmd_;
            }

            Setpoint sp;
            sp.header.stamp = now;
            sp.header.frame_id = base_frame_;
            sp.velocity_measured.x = sensors.vel_x;
            sp.velocity_measured.y = sensors.vel_y;
            sp.velocity_measured.z = sensors.vel_z;
            sp.velocity_measured_valid = sensors.vel_valid;
            sp.pose_error.orientation.w = 1.0;

            populateAttitudeSetpoint(sensors, cmd, dt, sp);
            state_changed = populateVerticalSetpoint(sensors, cmd, dt, sp);
            populateHorizontalSetpoint(sensors, cmd, sp);

            sp.reset_integrators = pending_reset_;
            pending_reset_ = false;
            setpoint_pub_->publish(sp);
        }

        if (state_changed || (now - last_state_pub_time_).seconds() >= STATE_PUBLISH_PERIOD_SEC)
        {
            state_pub_->publish(buildAssistState(
                now, sensors.dvl_valid, sensors.imu_valid, sensors.depth_valid));
            last_state_pub_time_ = now;
        }
    }


    AssistedTeleopController::SensorSnapshot AssistedTeleopController::sampleSensors(
        const rclcpp::Time & now) const
    {
        SensorSnapshot s;
        s.ukf_fresh = have_odom_ && isFresh(now, last_odom_time_, sensor_timeout_sec_);
        s.imu_fresh = have_imu_ && isFresh(now, last_imu_time_, sensor_timeout_sec_);
        s.depth_pose_fresh =
            have_depth_pose_ && isFresh(now, last_depth_pose_time_, sensor_timeout_sec_);
        s.dvl_vel_fresh =
            have_dvl_vel_ && isFresh(now, last_dvl_vel_time_, dvl_timeout_sec_);
        s.dvl_alt_fresh =
            have_dvl_alt_ && isFresh(now, last_dvl_alt_time_, dvl_timeout_sec_);
        s.dvl_valid = s.dvl_vel_fresh || s.dvl_alt_fresh;

        s.imu_valid = getCurrentOrientation(s.ukf_fresh, s.imu_fresh, s.q_current);
        s.depth_valid = getCurrentDepth(s.depth_pose_fresh, s.ukf_fresh, s.current_depth);

        if (s.dvl_vel_fresh)
        {
            s.vel_valid = true;
            if (s.ukf_fresh)
            {
                s.vel_x = latest_odom_->twist.twist.linear.x;
                s.vel_y = latest_odom_->twist.twist.linear.y;
                s.vel_z = latest_odom_->twist.twist.linear.z;
            }
            else
            {
                s.vel_x = dvl_vel_body_.x();
                s.vel_y = dvl_vel_body_.y();
                s.vel_z = dvl_vel_body_.z();
            }
        }
        else if (use_sim_ && s.ukf_fresh)
        {
            s.vel_valid = true;
            s.vel_x = latest_odom_->twist.twist.linear.x;
            s.vel_y = latest_odom_->twist.twist.linear.y;
            s.vel_z = latest_odom_->twist.twist.linear.z;
        }

        return s;
    }


    void AssistedTeleopController::populateAttitudeSetpoint(
        const SensorSnapshot & sensors,
        const geometry_msgs::msg::Twist & cmd,
        double dt,
        steelhead_interfaces::msg::ControlSetpoint & sp)
    {
        using Setpoint = steelhead_interfaces::msg::ControlSetpoint;

        if (!sensors.imu_valid)
        {
            sp.stabilize_roll_pitch = false;
            sp.yaw_mode = Setpoint::MODE_DIRECT;
            sp.feedforward.torque.z = yaw_ff_ * cmd.angular.z;
            return;
        }

        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        tf2::Matrix3x3(sensors.q_current).getRPY(roll, pitch, yaw);

        // Compute body-frame leveling error independently of yaw error so large
        // heading errors (e.g. 90/180 deg) do not invert roll/pitch torque signs.
        tf2::Quaternion q_level;
        q_level.setRPY(0.0, 0.0, yaw);
        tf2::Quaternion q_level_err = (sensors.q_current.inverse() * q_level).normalized();
        if (q_level_err.w() < 0.0)
        {
            q_level_err.setValue(
                -q_level_err.x(), -q_level_err.y(), -q_level_err.z(), -q_level_err.w());
        }

        double err_roll = 0.0;
        double err_pitch = 0.0;
        double unused_yaw = 0.0;
        tf2::Matrix3x3(q_level_err).getRPY(err_roll, err_pitch, unused_yaw);

        double err_yaw = 0.0;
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
            err_yaw = normalizeAngle(target_yaw_ - yaw);
            sp.yaw_mode = Setpoint::MODE_POSITION;
            sp.feedforward.torque.z = 0.0;
        }
        else
        {
            target_yaw_ = yaw;
            heading_latched_ = true;
            sp.yaw_mode = Setpoint::MODE_DIRECT;
            sp.feedforward.torque.z = yaw_ff_ * cmd.angular.z;
        }

        tf2::Quaternion q_err;
        q_err.setRPY(err_roll, err_pitch, err_yaw);
        q_err.normalize();
        sp.pose_error.orientation.x = q_err.x();
        sp.pose_error.orientation.y = q_err.y();
        sp.pose_error.orientation.z = q_err.z();
        sp.pose_error.orientation.w = q_err.w();
        sp.stabilize_roll_pitch = true;
    }


    bool AssistedTeleopController::populateVerticalSetpoint(
        const SensorSnapshot & sensors,
        const geometry_msgs::msg::Twist & cmd,
        double dt,
        steelhead_interfaces::msg::ControlSetpoint & sp)
    {
        using Setpoint = steelhead_interfaces::msg::ControlSetpoint;

        bool state_changed = false;
        if (vertical_mode_ == steelhead_interfaces::msg::AssistState::VERTICAL_ALTITUDE_LOCK &&
            !sensors.dvl_alt_fresh)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "DVL altitude lock lost; falling back from altitude lock.");
            if (sensors.depth_valid)
            {
                vertical_mode_ = steelhead_interfaces::msg::AssistState::VERTICAL_DEPTH_LOCK;
                target_depth_ = std::clamp(sensors.current_depth, min_depth_, max_depth_);
                depth_latched_ = true;
            }
            else
            {
                vertical_mode_ = steelhead_interfaces::msg::AssistState::VERTICAL_MANUAL;
            }
            state_changed = true;
        }

        const bool z_active = std::fabs(cmd.linear.z) > stick_deadband_;

        if (vertical_mode_ == steelhead_interfaces::msg::AssistState::VERTICAL_DEPTH_LOCK &&
            sensors.depth_valid)
        {
            if (sensors.vel_valid)
            {
                if (z_active)
                {
                    depth_latched_ = false;
                    double cmd_vz = cmd.linear.z;
                    if ((cmd_vz > 0.0 && sensors.current_depth <= min_depth_) ||
                        (cmd_vz < 0.0 && sensors.current_depth >= max_depth_))
                    {
                        cmd_vz = 0.0;
                    }
                    target_depth_ = std::clamp(sensors.current_depth, min_depth_, max_depth_);
                    sp.velocity_target.linear.z = cmd_vz;
                    sp.feedforward.force.z = buoyancy_ff_;
                    sp.z_mode = Setpoint::MODE_VELOCITY;
                }
                else
                {
                    if (!depth_latched_)
                    {
                        if (std::fabs(sensors.vel_z) > pos_hold_settle_speed_)
                        {
                            target_depth_ =
                                std::clamp(sensors.current_depth, min_depth_, max_depth_);
                            sp.velocity_target.linear.z = 0.0;
                            sp.feedforward.force.z = buoyancy_ff_;
                            sp.z_mode = Setpoint::MODE_VELOCITY;
                            return state_changed;
                        }
                        target_depth_ = std::clamp(sensors.current_depth, min_depth_, max_depth_);
                        depth_latched_ = true;
                    }
                    sp.pose_error.position.z = sensors.current_depth - target_depth_;
                    sp.velocity_target.linear.z = 0.0;
                    sp.feedforward.force.z = buoyancy_ff_;
                    sp.z_mode = Setpoint::MODE_CASCADED;
                }
            }
            else
            {
                if (!depth_latched_)
                {
                    target_depth_ = std::clamp(sensors.current_depth, min_depth_, max_depth_);
                    depth_latched_ = true;
                }
                if (z_active)
                {
                    const double clamped_depth =
                        std::clamp(sensors.current_depth, min_depth_, max_depth_);
                    target_depth_ = std::clamp(
                        target_depth_ - cmd.linear.z * dt, min_depth_, max_depth_);
                    target_depth_ = std::clamp(
                        target_depth_,
                        std::max(min_depth_, clamped_depth - MAX_VERTICAL_TARGET_LEAD),
                        std::min(max_depth_, clamped_depth + MAX_VERTICAL_TARGET_LEAD));
                }
                sp.pose_error.position.z = sensors.current_depth - target_depth_;
                sp.velocity_target.linear.z = 0.0;
                sp.feedforward.force.z = buoyancy_ff_;
                sp.z_mode = Setpoint::MODE_POSITION;
            }
        }
        else if (
            vertical_mode_ == steelhead_interfaces::msg::AssistState::VERTICAL_ALTITUDE_LOCK &&
            sensors.dvl_alt_fresh)
        {
            if (sensors.vel_valid)
            {
                if (z_active)
                {
                    alt_latched_ = false;
                    double cmd_vz = cmd.linear.z;
                    if ((cmd_vz < 0.0 && current_altitude_ <= min_altitude_) ||
                        (cmd_vz > 0.0 && current_altitude_ >= max_altitude_))
                    {
                        cmd_vz = 0.0;
                    }
                    target_altitude_ =
                        std::clamp(current_altitude_, min_altitude_, max_altitude_);
                    sp.velocity_target.linear.z = cmd_vz;
                    sp.feedforward.force.z = buoyancy_ff_;
                    sp.z_mode = Setpoint::MODE_VELOCITY;
                }
                else
                {
                    if (!alt_latched_)
                    {
                        if (std::fabs(sensors.vel_z) > pos_hold_settle_speed_)
                        {
                            target_altitude_ =
                                std::clamp(current_altitude_, min_altitude_, max_altitude_);
                            sp.velocity_target.linear.z = 0.0;
                            sp.feedforward.force.z = buoyancy_ff_;
                            sp.z_mode = Setpoint::MODE_VELOCITY;
                            return state_changed;
                        }
                        target_altitude_ =
                            std::clamp(current_altitude_, min_altitude_, max_altitude_);
                        alt_latched_ = true;
                    }
                    sp.pose_error.position.z = target_altitude_ - current_altitude_;
                    sp.velocity_target.linear.z = 0.0;
                    sp.feedforward.force.z = buoyancy_ff_;
                    sp.z_mode = Setpoint::MODE_CASCADED;
                }
            }
            else
            {
                if (!alt_latched_)
                {
                    target_altitude_ =
                        std::clamp(current_altitude_, min_altitude_, max_altitude_);
                    alt_latched_ = true;
                }
                if (z_active)
                {
                    const double clamped_alt =
                        std::clamp(current_altitude_, min_altitude_, max_altitude_);
                    target_altitude_ = std::clamp(
                        target_altitude_ + cmd.linear.z * dt, min_altitude_, max_altitude_);
                    target_altitude_ = std::clamp(
                        target_altitude_,
                        std::max(min_altitude_, clamped_alt - MAX_VERTICAL_TARGET_LEAD),
                        std::min(max_altitude_, clamped_alt + MAX_VERTICAL_TARGET_LEAD));
                }
                sp.pose_error.position.z = target_altitude_ - current_altitude_;
                sp.velocity_target.linear.z = 0.0;
                sp.feedforward.force.z = buoyancy_ff_;
                sp.z_mode = Setpoint::MODE_POSITION;
            }
        }
        else
        {
            if (sensors.depth_valid)
            {
                target_depth_ = std::clamp(sensors.current_depth, min_depth_, max_depth_);
            }
            if (sensors.dvl_alt_fresh)
            {
                target_altitude_ = std::clamp(current_altitude_, min_altitude_, max_altitude_);
            }
            sp.velocity_target.linear.z = cmd.linear.z;
            if (velocity_assist_ && sensors.vel_valid)
            {
                sp.z_mode = Setpoint::MODE_VELOCITY;
                sp.feedforward.force.z = buoyancy_ff_;
            }
            else
            {
                sp.z_mode = Setpoint::MODE_DIRECT;
                sp.feedforward.force.z = manual_force_z_scale_ * cmd.linear.z + buoyancy_ff_;
            }
        }

        return state_changed;
    }


    void AssistedTeleopController::populateHorizontalSetpoint(
        const SensorSnapshot & sensors,
        const geometry_msgs::msg::Twist & cmd,
        steelhead_interfaces::msg::ControlSetpoint & sp)
    {
        using Setpoint = steelhead_interfaces::msg::ControlSetpoint;

        bool xy_active = std::hypot(cmd.linear.x, cmd.linear.y) > stick_deadband_;
        if (xy_active)
        {
            pos_latched_ = false;
        }

        if (position_hold_ && !xy_active && sensors.ukf_fresh && sensors.vel_valid)
        {
            double odom_x = latest_odom_->pose.pose.position.x;
            double odom_y = latest_odom_->pose.pose.position.y;
            if (!pos_latched_)
            {
                if (std::hypot(sensors.vel_x, sensors.vel_y) > pos_hold_settle_speed_)
                {
                    sp.velocity_target.linear.x = 0.0;
                    sp.velocity_target.linear.y = 0.0;
                    sp.x_mode = Setpoint::MODE_VELOCITY;
                    sp.y_mode = Setpoint::MODE_VELOCITY;
                    return;
                }
                target_x_ = odom_x;
                target_y_ = odom_y;
                pos_latched_ = true;
            }

            tf2::Vector3 err_world(target_x_ - odom_x, target_y_ - odom_y, 0.0);
            tf2::Vector3 err_body =
                sensors.imu_valid ? tf2::quatRotate(sensors.q_current.inverse(), err_world) : err_world;
            sp.pose_error.position.x = err_body.x();
            sp.pose_error.position.y = err_body.y();
            sp.velocity_target.linear.x = 0.0;
            sp.velocity_target.linear.y = 0.0;
            sp.x_mode = Setpoint::MODE_CASCADED;
            sp.y_mode = Setpoint::MODE_CASCADED;
        }
        else if (velocity_assist_ && sensors.vel_valid)
        {
            sp.velocity_target.linear.x = cmd.linear.x;
            sp.velocity_target.linear.y = cmd.linear.y;
            sp.x_mode = Setpoint::MODE_VELOCITY;
            sp.y_mode = Setpoint::MODE_VELOCITY;
        }
        else
        {
            sp.feedforward.force.x = manual_force_x_scale_ * cmd.linear.x;
            sp.feedforward.force.y = manual_force_y_scale_ * cmd.linear.y;
            sp.x_mode = Setpoint::MODE_DIRECT;
            sp.y_mode = Setpoint::MODE_DIRECT;
        }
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
            if (isValidQuaternion(q))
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
            if (!isValidQuaternion(q_sensor))
            {
                return false;
            }
            q_sensor.normalize();
            q_out = q_sensor;

            if (!latest_imu_->header.frame_id.empty() &&
                latest_imu_->header.frame_id != base_frame_)
            {
                bool have_rot =
                    has_cached_imu_rot_ && cached_imu_frame_ == latest_imu_->header.frame_id;
                if (!have_rot)
                {
                    std::string imu_tf_err;
                    if (tf_buffer_->canTransform(
                            base_frame_,
                            latest_imu_->header.frame_id,
                            tf2::TimePointZero,
                            &imu_tf_err))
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
                            if (isValidQuaternion(q_base_sensor))
                            {
                                cached_imu_base_to_sensor_inv_ =
                                    q_base_sensor.normalized().inverse();
                                cached_imu_frame_ = latest_imu_->header.frame_id;
                                has_cached_imu_rot_ = true;
                                have_rot = true;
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
                }

                if (have_rot)
                {
                    q_out = (q_sensor * cached_imu_base_to_sensor_inv_).normalized();
                }
            }
            return true;
        }

        return false;
    }


    bool AssistedTeleopController::getCurrentDepth(
        bool depth_pose_fresh,
        bool ukf_fresh,
        double & depth_out) const
    {
        if (depth_pose_fresh && latest_depth_pose_)
        {
            depth_out = -latest_depth_pose_->pose.pose.position.z;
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

        if (has_cached_dvl_rot_ && cached_dvl_frame_ == source_frame)
        {
            return tf2::quatRotate(cached_dvl_to_base_rot_, vec_in);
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
                    cached_dvl_to_base_rot_ = q.normalized();
                    cached_dvl_frame_ = source_frame;
                    has_cached_dvl_rot_ = true;
                    return tf2::quatRotate(cached_dvl_to_base_rot_, vec_in);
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


    void AssistedTeleopController::latchCurrentTargets(const rclcpp::Time & now)
    {
        depth_latched_ = false;
        alt_latched_ = false;
        heading_latched_ = false;
        pos_latched_ = false;

        SensorSnapshot sensors = sampleSensors(now);
        if (sensors.imu_valid)
        {
            double roll = 0.0;
            double pitch = 0.0;
            double yaw = 0.0;
            tf2::Matrix3x3(sensors.q_current).getRPY(roll, pitch, yaw);
            target_yaw_ = yaw;
            heading_latched_ = true;
        }

        if (sensors.depth_valid)
        {
            target_depth_ = std::clamp(sensors.current_depth, min_depth_, max_depth_);
            depth_latched_ = true;
        }

        if (sensors.dvl_alt_fresh)
        {
            target_altitude_ = std::clamp(current_altitude_, min_altitude_, max_altitude_);
            alt_latched_ = true;
        }

        if (sensors.ukf_fresh && latest_odom_)
        {
            target_x_ = latest_odom_->pose.pose.position.x;
            target_y_ = latest_odom_->pose.pose.position.y;
            pos_latched_ = true;
        }
    }


    bool AssistedTeleopController::isValidQuaternion(const tf2::Quaternion & q)
    {
        return std::isfinite(q.x()) &&
               std::isfinite(q.y()) &&
               std::isfinite(q.z()) &&
               std::isfinite(q.w()) &&
               q.length2() > 1e-12;
    }


    double AssistedTeleopController::normalizeAngle(double angle)
    {
        return std::atan2(std::sin(angle), std::cos(angle));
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
