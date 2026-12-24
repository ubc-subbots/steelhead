#include <chrono>
#include <cmath>
#include <memory>

#include <steelhead_controls/pid_controller.hpp>

using std::placeholders::_1;
using namespace std::chrono_literals;

namespace steelhead_controls
{

  namespace
  {
    rcl_interfaces::msg::ParameterDescriptor makeDoubleRangeDescriptor(
      double min_val, double max_val, const std::string & description)
    {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.description = description;
      rcl_interfaces::msg::FloatingPointRange range;
      range.from_value = min_val;
      range.to_value = max_val;
      range.step = 0.0;
      descriptor.floating_point_range.push_back(range);
      return descriptor;
    }
  }  // namespace

  PidController::PidController(const rclcpp::NodeOptions & options)
  : Node("pid_controller", options)
  {
    use_control_mode_ = this->declare_parameter<bool>("use_control_mode", false);
    std::string output_forces_topic = this->declare_parameter<std::string>(
      "output_forces_topic", "/steelhead/controls/input_forces");
    int initial_mode = static_cast<int>(this->declare_parameter<int>(
      "initial_mode", steelhead_interfaces::msg::ControlMode::AUTO));
    if (initial_mode < steelhead_interfaces::msg::ControlMode::MANUAL ||
        initial_mode > steelhead_interfaces::msg::ControlMode::ESTOP)
    {
      initial_mode = steelhead_interfaces::msg::ControlMode::AUTO;
    }
    active_mode_ = static_cast<uint8_t>(initial_mode);
    auto_setpoint_timeout_sec_ =
      this->declare_parameter<double>("auto_setpoint_timeout_sec", 0.5);

    auto control_loop_time = 5ms;
    control_loop_timer_ = create_wall_timer(
      control_loop_time, std::bind(&PidController::control_loop, this));

    // ROS2 setup
    sub_ = create_subscription<geometry_msgs::msg::Pose>(
      "/steelhead/controls/input_pose",
      10,
      std::bind(&PidController::pose_update, this, _1));

    assisted_setpoint_sub_ =
      create_subscription<steelhead_interfaces::msg::ControlSetpoint>(
        "/steelhead/controls/assisted/setpoint",
        10,
        std::bind(&PidController::assisted_setpoint_update, this, _1));

    auto_setpoint_sub_ =
      create_subscription<steelhead_interfaces::msg::ControlSetpoint>(
        "/steelhead/controls/auto/setpoint",
        10,
        std::bind(&PidController::auto_setpoint_update, this, _1));

    auto mode_qos = rclcpp::QoS(1).reliable().transient_local();
    active_mode_sub_ =
      create_subscription<steelhead_interfaces::msg::ControlMode>(
        "/steelhead/controls/active_mode",
        mode_qos,
        std::bind(&PidController::active_mode_update, this, _1));

    pub_ = create_publisher<geometry_msgs::msg::Wrench>(output_forces_topic, 10);

    RCLCPP_INFO(this->get_logger(), "PID Controller starting!");

    const auto force_pid_desc =
      makeDoubleRangeDescriptor(0.0, 150.0, "Position/attitude PID gain");
    const auto vel_pid_desc =
      makeDoubleRangeDescriptor(0.0, 100.0, "Inner linear velocity PID gain");
    const auto outer_pos_desc =
      makeDoubleRangeDescriptor(0.0, 10.0, "Outer position-to-velocity gain");
    const auto vel_limit_desc =
      makeDoubleRangeDescriptor(0.0, 5.0, "Maximum velocity command (m/s)");
    const auto wrench_limit_desc =
      makeDoubleRangeDescriptor(0.0, 100.0, "Maximum output force/torque limit");

    float x_p = static_cast<float>(this->declare_parameter("force_x_p", 0.0, force_pid_desc));
    float x_i = static_cast<float>(this->declare_parameter("force_x_i", 0.0, force_pid_desc));
    float x_d = static_cast<float>(this->declare_parameter("force_x_d", 0.0, force_pid_desc));
    float y_p = static_cast<float>(this->declare_parameter("force_y_p", 0.0, force_pid_desc));
    float y_i = static_cast<float>(this->declare_parameter("force_y_i", 0.0, force_pid_desc));
    float y_d = static_cast<float>(this->declare_parameter("force_y_d", 0.0, force_pid_desc));
    float z_p = static_cast<float>(this->declare_parameter("force_z_p", 0.0, force_pid_desc));
    float z_i = static_cast<float>(this->declare_parameter("force_z_i", 0.0, force_pid_desc));
    float z_d = static_cast<float>(this->declare_parameter("force_z_d", 0.0, force_pid_desc));
    float roll_p = static_cast<float>(this->declare_parameter("force_roll_p", 0.0, force_pid_desc));
    float roll_i = static_cast<float>(this->declare_parameter("force_roll_i", 0.0, force_pid_desc));
    float roll_d = static_cast<float>(this->declare_parameter("force_roll_d", 0.0, force_pid_desc));
    float pitch_p = static_cast<float>(this->declare_parameter("force_pitch_p", 0.0, force_pid_desc));
    float pitch_i = static_cast<float>(this->declare_parameter("force_pitch_i", 0.0, force_pid_desc));
    float pitch_d = static_cast<float>(this->declare_parameter("force_pitch_d", 0.0, force_pid_desc));
    float yaw_p = static_cast<float>(this->declare_parameter("force_yaw_p", 0.0, force_pid_desc));
    float yaw_i = static_cast<float>(this->declare_parameter("force_yaw_i", 0.0, force_pid_desc));
    float yaw_d = static_cast<float>(this->declare_parameter("force_yaw_d", 0.0, force_pid_desc));

    float vx_p = static_cast<float>(this->declare_parameter("vel_x_p", 20.0, vel_pid_desc));
    float vx_i = static_cast<float>(this->declare_parameter("vel_x_i", 2.0, vel_pid_desc));
    float vx_d = static_cast<float>(this->declare_parameter("vel_x_d", 0.0, vel_pid_desc));
    float vy_p = static_cast<float>(this->declare_parameter("vel_y_p", 20.0, vel_pid_desc));
    float vy_i = static_cast<float>(this->declare_parameter("vel_y_i", 2.0, vel_pid_desc));
    float vy_d = static_cast<float>(this->declare_parameter("vel_y_d", 0.0, vel_pid_desc));
    float vz_p = static_cast<float>(this->declare_parameter("vel_z_p", 25.0, vel_pid_desc));
    float vz_i = static_cast<float>(this->declare_parameter("vel_z_i", 3.0, vel_pid_desc));
    float vz_d = static_cast<float>(this->declare_parameter("vel_z_d", 0.0, vel_pid_desc));

    kp_xy_pos_ = static_cast<float>(this->declare_parameter("kp_xy_pos", 1.2, outer_pos_desc));
    kp_z_pos_ = static_cast<float>(this->declare_parameter("kp_z_pos", 1.0, outer_pos_desc));
    max_vx_ = static_cast<float>(this->declare_parameter("max_vx", 1.0, vel_limit_desc));
    max_vy_ = static_cast<float>(this->declare_parameter("max_vy", 0.8, vel_limit_desc));
    max_vz_ = static_cast<float>(this->declare_parameter("max_vz", 0.5, vel_limit_desc));
    max_hold_vel_ = static_cast<float>(this->declare_parameter("max_hold_vel", 0.5, vel_limit_desc));
    max_force_x_ = static_cast<float>(this->declare_parameter("max_force_x", 30.0, wrench_limit_desc));
    max_force_y_ = static_cast<float>(this->declare_parameter("max_force_y", 30.0, wrench_limit_desc));
    max_force_z_ = static_cast<float>(this->declare_parameter("max_force_z", 30.0, wrench_limit_desc));
    max_torque_x_ = static_cast<float>(this->declare_parameter("max_torque_x", 20.0, wrench_limit_desc));
    max_torque_y_ = static_cast<float>(this->declare_parameter("max_torque_y", 20.0, wrench_limit_desc));
    max_torque_z_ = static_cast<float>(this->declare_parameter("max_torque_z", 20.0, wrench_limit_desc));

    pid_force_x.load(x_p, x_i, x_d);
    pid_force_y.load(y_p, y_i, y_d);
    pid_force_z.load(z_p, z_i, z_d);
    pid_vel_x.load(vx_p, vx_i, vx_d);
    pid_vel_y.load(vy_p, vy_i, vy_d);
    pid_vel_z.load(vz_p, vz_i, vz_d);
    pid_roll.load(roll_p, roll_i, roll_d);
    pid_pitch.load(pitch_p, pitch_i, pitch_d);
    pid_yaw.load(yaw_p, yaw_i, yaw_d);

    param_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&PidController::parametersCallback, this, _1));

    RCLCPP_INFO(
      this->get_logger(),
      "PID Controller successfully started (use_control_mode=%s, output=%s)!",
      use_control_mode_ ? "true" : "false",
      output_forces_topic.c_str());
  }

  PidController::~PidController()
  {
  }

  void PidController::pose_update(const geometry_msgs::msg::Pose::SharedPtr msg)
  {
    cur_pose = msg;
    has_new_pose_ = true;
  }

  void PidController::assisted_setpoint_update(
    const steelhead_interfaces::msg::ControlSetpoint::SharedPtr msg)
  {
    assisted_setpoint_ = msg;
    has_new_assisted_setpoint_ = true;
  }

  void PidController::auto_setpoint_update(
    const steelhead_interfaces::msg::ControlSetpoint::SharedPtr msg)
  {
    auto_setpoint_ = msg;
    has_new_auto_setpoint_ = true;
    has_auto_setpoint_ = true;
    last_auto_setpoint_time_ = this->now();
  }

  void PidController::active_mode_update(
    const steelhead_interfaces::msg::ControlMode::SharedPtr msg)
  {
    if (msg->mode == active_mode_)
    {
      return;
    }
    active_mode_ = msg->mode;
    if (use_control_mode_)
    {
      resetAllPids();
      has_new_pose_ = false;
      has_new_assisted_setpoint_ = false;
      has_new_auto_setpoint_ = false;
      has_last_pose_time_ = false;
    }
  }

  void PidController::control_loop()
  {
    rclcpp::Time now = this->now();
    if (now.nanoseconds() == 0)
    {
      return;
    }

    bool use_setpoint = false;
    steelhead_interfaces::msg::ControlSetpoint::SharedPtr active_setpoint;
    bool use_pose = false;

    if (!use_control_mode_)
    {
      if (!cur_pose || !has_new_pose_)
      {
        return;
      }
      has_new_pose_ = false;
      use_pose = true;
    }
    else if (active_mode_ == steelhead_interfaces::msg::ControlMode::ASSISTED)
    {
      if (!assisted_setpoint_ || !has_new_assisted_setpoint_)
      {
        return;
      }
      has_new_assisted_setpoint_ = false;
      active_setpoint = assisted_setpoint_;
      use_setpoint = true;
    }
    else if (active_mode_ == steelhead_interfaces::msg::ControlMode::AUTO)
    {
      bool auto_sp_fresh = has_auto_setpoint_ && auto_setpoint_ &&
        last_auto_setpoint_time_.nanoseconds() != 0 &&
        (now - last_auto_setpoint_time_).seconds() <= auto_setpoint_timeout_sec_;
      if (auto_sp_fresh)
      {
        if (!has_new_auto_setpoint_)
        {
          return;
        }
        has_new_auto_setpoint_ = false;
        active_setpoint = auto_setpoint_;
        use_setpoint = true;
      }
      else
      {
        if (!cur_pose || !has_new_pose_)
        {
          return;
        }
        has_new_pose_ = false;
        use_pose = true;
      }
    }
    else
    {
      return;
    }

    if (!has_last_pose_time_)
    {
      last_pose_time_ = now;
      has_last_pose_time_ = true;
      return;
    }

    float dt = static_cast<float>((now - last_pose_time_).seconds());
    if (dt <= 1e-4f)
    {
      return;
    }
    dt = std::min(dt, 0.5f);
    last_pose_time_ = now;

    if (use_setpoint && active_setpoint)
    {
      pub_->publish(computeSetpointWrench(*active_setpoint, dt));
    }
    else if (use_pose && cur_pose)
    {
      pub_->publish(computePoseWrench(*cur_pose, dt));
    }
  }

  geometry_msgs::msg::Wrench PidController::computePoseWrench(
    const geometry_msgs::msg::Pose & pose, float dt)
  {
    tf2::Quaternion current_pose_q(
      pose.orientation.x,
      pose.orientation.y,
      pose.orientation.z,
      pose.orientation.w);
    double current_pose_roll = 0.0;
    double current_pose_pitch = 0.0;
    double current_pose_yaw = 0.0;
    if (current_pose_q.length2() > 1e-12)
    {
      current_pose_q.normalize();
      tf2::Matrix3x3(current_pose_q).getRPY(
        current_pose_roll, current_pose_pitch, current_pose_yaw);
    }

    float pos_x_error = static_cast<float>(pose.position.x);
    float pos_y_error = static_cast<float>(pose.position.y);
    float pos_z_error = static_cast<float>(pose.position.z);
    float roll_error = !std::isnan(current_pose_roll)
      ? static_cast<float>(current_pose_roll) : 0.0f;
    float pitch_error = !std::isnan(current_pose_pitch)
      ? static_cast<float>(current_pose_pitch) : 0.0f;
    float yaw_error = !std::isnan(current_pose_yaw)
      ? static_cast<float>(current_pose_yaw) : 0.0f;

    geometry_msgs::msg::Wrench wrench_out;
    wrench_out.force.x = pid_force_x.update(pos_x_error, dt);
    wrench_out.force.y = pid_force_y.update(pos_y_error, dt);
    wrench_out.force.z = pid_force_z.update(pos_z_error, dt);
    wrench_out.torque.x = pid_roll.update(roll_error, dt);
    wrench_out.torque.y = pid_pitch.update(pitch_error, dt);
    wrench_out.torque.z = pid_yaw.update(yaw_error, dt);

    if (use_control_mode_)
    {
      wrench_out.force.x = clampForce(static_cast<float>(wrench_out.force.x), max_force_x_);
      wrench_out.force.y = clampForce(static_cast<float>(wrench_out.force.y), max_force_y_);
      wrench_out.force.z = clampForce(static_cast<float>(wrench_out.force.z), max_force_z_);
      wrench_out.torque.x = clampForce(static_cast<float>(wrench_out.torque.x), max_torque_x_);
      wrench_out.torque.y = clampForce(static_cast<float>(wrench_out.torque.y), max_torque_y_);
      wrench_out.torque.z = clampForce(static_cast<float>(wrench_out.torque.z), max_torque_z_);
    }

    return wrench_out;
  }

  geometry_msgs::msg::Wrench PidController::computeSetpointWrench(
    const steelhead_interfaces::msg::ControlSetpoint & sp, float dt)
  {
    using Setpoint = steelhead_interfaces::msg::ControlSetpoint;

    if (sp.reset_integrators)
    {
      resetAllPids();
    }

    if (sp.x_mode != prev_x_mode_)
    {
      pid_force_x.reset();
      pid_vel_x.reset();
      prev_x_mode_ = sp.x_mode;
    }
    if (sp.y_mode != prev_y_mode_)
    {
      pid_force_y.reset();
      pid_vel_y.reset();
      prev_y_mode_ = sp.y_mode;
    }
    if (sp.z_mode != prev_z_mode_)
    {
      pid_force_z.reset();
      pid_vel_z.reset();
      prev_z_mode_ = sp.z_mode;
    }
    if (sp.yaw_mode != prev_yaw_mode_)
    {
      pid_yaw.reset();
      prev_yaw_mode_ = sp.yaw_mode;
    }

    geometry_msgs::msg::Wrench wrench_out;
    wrench_out.force.x = clampForce(
      computeLinearAxis(
        sp.x_mode,
        static_cast<float>(sp.pose_error.position.x),
        static_cast<float>(sp.velocity_target.linear.x),
        static_cast<float>(sp.velocity_measured.x),
        sp.velocity_measured_valid,
        static_cast<float>(sp.feedforward.force.x),
        kp_xy_pos_,
        max_vx_,
        max_hold_vel_,
        pid_force_x,
        pid_vel_x,
        dt),
      max_force_x_);

    wrench_out.force.y = clampForce(
      computeLinearAxis(
        sp.y_mode,
        static_cast<float>(sp.pose_error.position.y),
        static_cast<float>(sp.velocity_target.linear.y),
        static_cast<float>(sp.velocity_measured.y),
        sp.velocity_measured_valid,
        static_cast<float>(sp.feedforward.force.y),
        kp_xy_pos_,
        max_vy_,
        max_hold_vel_,
        pid_force_y,
        pid_vel_y,
        dt),
      max_force_y_);

    wrench_out.force.z = clampForce(
      computeLinearAxis(
        sp.z_mode,
        static_cast<float>(sp.pose_error.position.z),
        static_cast<float>(sp.velocity_target.linear.z),
        static_cast<float>(sp.velocity_measured.z),
        sp.velocity_measured_valid,
        static_cast<float>(sp.feedforward.force.z),
        kp_z_pos_,
        max_vz_,
        max_vz_,
        pid_force_z,
        pid_vel_z,
        dt),
      max_force_z_);

    tf2::Quaternion err_q(
      sp.pose_error.orientation.x,
      sp.pose_error.orientation.y,
      sp.pose_error.orientation.z,
      sp.pose_error.orientation.w);
    double err_roll = 0.0;
    double err_pitch = 0.0;
    double err_yaw = 0.0;
    if (err_q.length2() > 1e-12)
    {
      err_q.normalize();
      tf2::Matrix3x3(err_q).getRPY(err_roll, err_pitch, err_yaw);
    }

    if (sp.stabilize_roll_pitch)
    {
      wrench_out.torque.x = clampForce(
        pid_roll.update(static_cast<float>(std::isnan(err_roll) ? 0.0 : err_roll), dt) +
          static_cast<float>(sp.feedforward.torque.x),
        max_torque_x_);
      wrench_out.torque.y = clampForce(
        pid_pitch.update(static_cast<float>(std::isnan(err_pitch) ? 0.0 : err_pitch), dt) +
          static_cast<float>(sp.feedforward.torque.y),
        max_torque_y_);
    }
    else
    {
      wrench_out.torque.x = clampForce(
        static_cast<float>(sp.feedforward.torque.x), max_torque_x_);
      wrench_out.torque.y = clampForce(
        static_cast<float>(sp.feedforward.torque.y), max_torque_y_);
    }

    if (sp.yaw_mode == Setpoint::MODE_POSITION)
    {
      wrench_out.torque.z = clampForce(
        pid_yaw.update(static_cast<float>(std::isnan(err_yaw) ? 0.0 : err_yaw), dt) +
          static_cast<float>(sp.feedforward.torque.z),
        max_torque_z_);
    }
    else
    {
      wrench_out.torque.z = clampForce(
        static_cast<float>(sp.feedforward.torque.z), max_torque_z_);
    }

    return wrench_out;
  }

  float PidController::computeLinearAxis(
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
    float dt)
  {
    using Setpoint = steelhead_interfaces::msg::ControlSetpoint;

    switch (mode)
    {
      case Setpoint::MODE_DIRECT:
        return ff;
      case Setpoint::MODE_POSITION:
        return pos_pid.update(pos_error, dt) + ff;
      case Setpoint::MODE_VELOCITY:
        if (!vel_valid)
        {
          return ff;
        }
        {
          float v_des = max_vel > 0.0f
            ? std::clamp(vel_target, -max_vel, max_vel) : vel_target;
          return vel_pid.update(v_des - vel_measured, dt) + ff;
        }
      case Setpoint::MODE_CASCADED:
        if (!vel_valid)
        {
          return pos_pid.update(pos_error, dt) + ff;
        }
        {
          float raw_v_des = kp_pos * pos_error + vel_target;
          float v_des = max_cascaded_vel > 0.0f
            ? std::clamp(raw_v_des, -max_cascaded_vel, max_cascaded_vel) : raw_v_des;
          return vel_pid.update(v_des - vel_measured, dt) + ff;
        }
      default:
        return ff;
    }
  }

  void PidController::resetAllPids()
  {
    pid_force_x.reset();
    pid_force_y.reset();
    pid_force_z.reset();
    pid_vel_x.reset();
    pid_vel_y.reset();
    pid_vel_z.reset();
    pid_roll.reset();
    pid_pitch.reset();
    pid_yaw.reset();
  }

  float PidController::clampForce(float value, float limit)
  {
    if (!std::isfinite(value))
    {
      return 0.0f;
    }
    if (limit > 0.0f)
    {
      return std::clamp(value, -limit, limit);
    }
    return value;
  }

  rcl_interfaces::msg::SetParametersResult PidController::parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "success";

    for (const auto & param : parameters)
    {
      const auto & name = param.get_name();
      if (name == "force_x_p") pid_force_x.Kp = static_cast<float>(param.as_double());
      else if (name == "force_x_i") pid_force_x.Ki = static_cast<float>(param.as_double());
      else if (name == "force_x_d") pid_force_x.Kd = static_cast<float>(param.as_double());
      else if (name == "force_y_p") pid_force_y.Kp = static_cast<float>(param.as_double());
      else if (name == "force_y_i") pid_force_y.Ki = static_cast<float>(param.as_double());
      else if (name == "force_y_d") pid_force_y.Kd = static_cast<float>(param.as_double());
      else if (name == "force_z_p") pid_force_z.Kp = static_cast<float>(param.as_double());
      else if (name == "force_z_i") pid_force_z.Ki = static_cast<float>(param.as_double());
      else if (name == "force_z_d") pid_force_z.Kd = static_cast<float>(param.as_double());
      else if (name == "force_roll_p") pid_roll.Kp = static_cast<float>(param.as_double());
      else if (name == "force_roll_i") pid_roll.Ki = static_cast<float>(param.as_double());
      else if (name == "force_roll_d") pid_roll.Kd = static_cast<float>(param.as_double());
      else if (name == "force_pitch_p") pid_pitch.Kp = static_cast<float>(param.as_double());
      else if (name == "force_pitch_i") pid_pitch.Ki = static_cast<float>(param.as_double());
      else if (name == "force_pitch_d") pid_pitch.Kd = static_cast<float>(param.as_double());
      else if (name == "force_yaw_p") pid_yaw.Kp = static_cast<float>(param.as_double());
      else if (name == "force_yaw_i") pid_yaw.Ki = static_cast<float>(param.as_double());
      else if (name == "force_yaw_d") pid_yaw.Kd = static_cast<float>(param.as_double());
      else if (name == "vel_x_p") pid_vel_x.Kp = static_cast<float>(param.as_double());
      else if (name == "vel_x_i") pid_vel_x.Ki = static_cast<float>(param.as_double());
      else if (name == "vel_x_d") pid_vel_x.Kd = static_cast<float>(param.as_double());
      else if (name == "vel_y_p") pid_vel_y.Kp = static_cast<float>(param.as_double());
      else if (name == "vel_y_i") pid_vel_y.Ki = static_cast<float>(param.as_double());
      else if (name == "vel_y_d") pid_vel_y.Kd = static_cast<float>(param.as_double());
      else if (name == "vel_z_p") pid_vel_z.Kp = static_cast<float>(param.as_double());
      else if (name == "vel_z_i") pid_vel_z.Ki = static_cast<float>(param.as_double());
      else if (name == "vel_z_d") pid_vel_z.Kd = static_cast<float>(param.as_double());
      else if (name == "kp_xy_pos") kp_xy_pos_ = static_cast<float>(param.as_double());
      else if (name == "kp_z_pos") kp_z_pos_ = static_cast<float>(param.as_double());
      else if (name == "max_vx") max_vx_ = static_cast<float>(param.as_double());
      else if (name == "max_vy") max_vy_ = static_cast<float>(param.as_double());
      else if (name == "max_vz") max_vz_ = static_cast<float>(param.as_double());
      else if (name == "max_hold_vel") max_hold_vel_ = static_cast<float>(param.as_double());
      else if (name == "max_force_x") max_force_x_ = static_cast<float>(param.as_double());
      else if (name == "max_force_y") max_force_y_ = static_cast<float>(param.as_double());
      else if (name == "max_force_z") max_force_z_ = static_cast<float>(param.as_double());
      else if (name == "max_torque_x") max_torque_x_ = static_cast<float>(param.as_double());
      else if (name == "max_torque_y") max_torque_y_ = static_cast<float>(param.as_double());
      else if (name == "max_torque_z") max_torque_z_ = static_cast<float>(param.as_double());
    }

    return result;
  }
}  // namespace steelhead_controls

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions();
  rclcpp::spin(std::make_shared<steelhead_controls::PidController>(options));
  rclcpp::shutdown();
  return 0;
}
