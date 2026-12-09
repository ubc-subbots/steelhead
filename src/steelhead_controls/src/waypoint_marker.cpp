#include "steelhead_controls/waypoint_marker.hpp"
using std::placeholders::_1;

namespace steelhead_controls
{

  WaypointMarker::WaypointMarker(const rclcpp::NodeOptions &options)
      : Node("waypoint_marker", options),
        waypoint_set_(false),
        distance_roll(M_PI),
        distance_pitch(M_PI),
        distance_yaw(M_PI),
        waypoint_achieved_(false),
        waypoint_being_achieved_(false)
  {

    publisher_ = this->create_publisher<steelhead_interfaces::msg::Waypoint>("/steelhead/controls/waypoint_marker/current_goal", rclcpp::QoS(10));

    error_publisher_ = this->create_publisher<geometry_msgs::msg::Pose>("/steelhead/controls/input_pose", rclcpp::QoS(10));

    goal_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/steelhead/controls/waypoint_marker/goal_pose", rclcpp::QoS(10));

    path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("/steelhead/controls/waypoint_marker/path", rclcpp::QoS(10));

    waypoint_path_.header.frame_id = "odom";

    state_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/steelhead/controls/ukf/odometry/filtered", 10, std::bind(&WaypointMarker::state_callback, this, _1));

    waypoint_subscription_ = this->create_subscription<steelhead_interfaces::msg::Waypoint>(
        "/steelhead/controls/waypoint_marker/set", 10, std::bind(&WaypointMarker::waypoint_callback, this, _1));

    RCLCPP_INFO(this->get_logger(), "Waypoint Marker successfully started!");
  }

  void WaypointMarker::state_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {

    current_pose_ = msg->pose.pose;

    if (waypoint_set_ || waypoint_achieved_)
    {

      // 1. Compute body-frame pose error against waypoint_.pose
      tf2::Quaternion current_q(
        current_pose_.orientation.x,
        current_pose_.orientation.y,
        current_pose_.orientation.z,
        current_pose_.orientation.w);
      if (current_q.length2() < 1e-12)
      {
        current_q.setValue(0.0, 0.0, 0.0, 1.0);
      }
      else
      {
        current_q.normalize();
      }

      tf2::Quaternion waypoint_q(
        waypoint_.pose.orientation.x,
        waypoint_.pose.orientation.y,
        waypoint_.pose.orientation.z,
        waypoint_.pose.orientation.w);
      if (waypoint_q.length2() < 1e-12)
      {
        waypoint_q.setValue(0.0, 0.0, 0.0, 1.0);
      }
      else
      {
        waypoint_q.normalize();
      }

      tf2::Quaternion q_error_body = current_q.inverse() * waypoint_q;
      q_error_body.normalize();
      if (q_error_body.w() < 0.0)
      {
        q_error_body.setValue(
          -q_error_body.x(),
          -q_error_body.y(),
          -q_error_body.z(),
          -q_error_body.w());
      }

      double error_roll, error_pitch, error_yaw;
      tf2::Matrix3x3(q_error_body).getRPY(error_roll, error_pitch, error_yaw);

      // Assign differences to error_pose_ in the base frame
      tf2::Vector3 error_v(
        waypoint_.pose.position.x - current_pose_.position.x,
        waypoint_.pose.position.y - current_pose_.position.y,
        waypoint_.pose.position.z - current_pose_.position.z);
      tf2::Vector3 error_v_final = tf2::quatRotate(current_q.inverse(), error_v);
      double raw_err_x = error_v_final.getX();
      double raw_err_y = error_v_final.getY();
      double raw_err_z = error_v_final.getZ();

      double pub_err_x = raw_err_x;
      double pub_err_y = raw_err_y;
      double xy_norm = std::hypot(raw_err_x, raw_err_y);
      if (xy_norm > 1.0)
      {
        pub_err_x = raw_err_x / xy_norm;
        pub_err_y = raw_err_y / xy_norm;
      }
      double pub_err_z = std::clamp(raw_err_z, -0.5, 0.5);

      error_pose_.position.x = pub_err_x;
      error_pose_.position.y = pub_err_y;
      error_pose_.position.z = pub_err_z;
      error_pose_.orientation.x = q_error_body.x();
      error_pose_.orientation.y = q_error_body.y();
      error_pose_.orientation.z = q_error_body.z();
      error_pose_.orientation.w = q_error_body.w();

      if (waypoint_set_)
      {
        if ( std::fabs(error_roll) <= std::fabs(distance_roll)
          && std::fabs(error_pitch) <= std::fabs(distance_pitch)
          && std::fabs(error_yaw) <= std::fabs(distance_yaw)
          && std::fabs(raw_err_x) <= waypoint_.distance.position.x
          && std::fabs(raw_err_y) <= waypoint_.distance.position.y
          && std::fabs(raw_err_z) <= waypoint_.distance.position.z)
        {
          // 2.1. If we are within max_pose_offset_, check duration
          if (waypoint_being_achieved_)
          {
            rclcpp::Time now = this->now();
            if ((now - last_stable_start_time_).seconds() >= waypoint_.duration)
            {
              waypoint_achieved_ = true;
              waypoint_set_ = false; // Waypoint achieved, continue holding this pose until next goal

              RCLCPP_INFO(this->get_logger(), "Stabilize Waypoint at: (x:%f, y:%f, z:%f), (x:%f, y:%f, z:%f, w:%f) achieved!", 
                          waypoint_.pose.position.x,
                          waypoint_.pose.position.y,
                          waypoint_.pose.position.z,
                          waypoint_.pose.orientation.x,
                          waypoint_.pose.orientation.y,
                          waypoint_.pose.orientation.z,
                          waypoint_.pose.orientation.w
                          );
            }
            // else keep waiting
          }
          else
          {
            if (waypoint_.type == waypoint_.STABILIZE) 
            {
              waypoint_being_achieved_ = true;
              last_stable_start_time_ = this->now();
            }
            else if (waypoint_.type == waypoint_.PASSTHROUGH)
            {
              // Passthrough waypoints have no duration requirements. 
              waypoint_achieved_ = true;
              waypoint_set_ = false; // Waypoint achieved, continue holding this pose until next goal

              RCLCPP_INFO(this->get_logger(), "Passthrough Waypoint at: (x:%f, y:%f, z:%f), (x:%f, y:%f, z:%f, w:%f) achieved!", 
                          waypoint_.pose.position.x,
                          waypoint_.pose.position.y,
                          waypoint_.pose.position.z,
                          waypoint_.pose.orientation.x,
                          waypoint_.pose.orientation.y,
                          waypoint_.pose.orientation.z,
                          waypoint_.pose.orientation.w
                          );
            }
            else 
            {
              RCLCPP_WARN(this->get_logger(), "Unknown waypoint type. Resetting waypoint marker. ");

              waypoint_set_ = false;
              waypoint_achieved_ = false;
              waypoint_being_achieved_ = false;
              return;

            }
          }
        }
        else
        {
          // 2.2 If we are not within max_pose_offset_, reset variables
          waypoint_being_achieved_ = false;
        }
      }

      auto reply_msg = steelhead_interfaces::msg::Waypoint();
      reply_msg.pose = waypoint_.pose;
      reply_msg.distance = waypoint_.distance;
      reply_msg.duration = waypoint_.duration;
      reply_msg.success = waypoint_achieved_;
      reply_msg.type = waypoint_.type;

      publisher_->publish(reply_msg);
      publish_visualization();
    }
    else
    {
      // Before any waypoint has been set, publish zero error with a valid identity quaternion
      error_pose_.position.x = 0.0;
      error_pose_.position.y = 0.0;
      error_pose_.position.z = 0.0;
      error_pose_.orientation.x = 0.0;
      error_pose_.orientation.y = 0.0;
      error_pose_.orientation.z = 0.0;
      error_pose_.orientation.w = 1.0;
    }
    error_publisher_->publish(error_pose_);

  }

  void WaypointMarker::waypoint_callback(const steelhead_interfaces::msg::Waypoint::SharedPtr msg)
  {

    if (waypoint_set_)
    {
      tf2::Quaternion tf2_quat_from_msg, tf2_quat_waypoint;
      tf2::fromMsg(msg->pose.orientation, tf2_quat_from_msg);
      tf2::fromMsg(waypoint_.pose.orientation, tf2_quat_waypoint);
      if (tf2_quat_from_msg.length2() < 1e-12)
      {
        tf2_quat_from_msg.setValue(0.0, 0.0, 0.0, 1.0);
      }
      else
      {
        tf2_quat_from_msg.normalize();
      }
      if (tf2_quat_waypoint.length2() < 1e-12)
      {
        tf2_quat_waypoint.setValue(0.0, 0.0, 0.0, 1.0);
      }
      else
      {
        tf2_quat_waypoint.normalize();
      }

      if (std::fabs(tf2_quat_waypoint.dot(tf2_quat_from_msg)) > 1.0 - 1e-5
        && std::fabs(msg->pose.position.x - waypoint_.pose.position.x) < 1e-4
        && std::fabs(msg->pose.position.y - waypoint_.pose.position.y) < 1e-4
        && std::fabs(msg->pose.position.z - waypoint_.pose.position.z) < 1e-4
        && msg->type == waypoint_.type
        && std::fabs(msg->duration - waypoint_.duration) < 1e-4
        && std::fabs(msg->distance.position.x - waypoint_.distance.position.x) < 1e-4
        && std::fabs(msg->distance.position.y - waypoint_.distance.position.y) < 1e-4
        && std::fabs(msg->distance.position.z - waypoint_.distance.position.z) < 1e-4)
      {
        RCLCPP_INFO(this->get_logger(), "Attempt to set an identical waypoint ignored. ");
        return;
      }
    }

    waypoint_set_ = true;
    waypoint_.pose = msg->pose;
    tf2::Quaternion waypoint_q(
      waypoint_.pose.orientation.x,
      waypoint_.pose.orientation.y,
      waypoint_.pose.orientation.z,
      waypoint_.pose.orientation.w);
    if (waypoint_q.length2() < 1e-12)
    {
      waypoint_q.setValue(0.0, 0.0, 0.0, 1.0);
    }
    else
    {
      waypoint_q.normalize();
    }
    waypoint_.pose.orientation.x = waypoint_q.x();
    waypoint_.pose.orientation.y = waypoint_q.y();
    waypoint_.pose.orientation.z = waypoint_q.z();
    waypoint_.pose.orientation.w = waypoint_q.w();

    waypoint_.duration = msg->duration;
    waypoint_.distance = msg->distance;
    waypoint_achieved_ = false;
    waypoint_being_achieved_ = false;
    waypoint_.type = msg->type;

    tf2::Quaternion distance_q(
      waypoint_.distance.orientation.x,
      waypoint_.distance.orientation.y,
      waypoint_.distance.orientation.z,
      waypoint_.distance.orientation.w);
    if (distance_q.length2() < 1e-12)
    {
      distance_roll = M_PI;
      distance_pitch = M_PI;
      distance_yaw = M_PI;
    }
    else
    {
      distance_q.normalize();
      tf2::Matrix3x3 distance_q_m(distance_q);
      distance_q_m.getRPY(distance_roll, distance_pitch, distance_yaw);
    }


    const rclcpp::Time stamp = this->now();
    if (waypoint_path_.poses.empty()
      || std::fabs(waypoint_.pose.position.x - waypoint_path_.poses.back().pose.position.x) > 1e-4
      || std::fabs(waypoint_.pose.position.y - waypoint_path_.poses.back().pose.position.y) > 1e-4
      || std::fabs(waypoint_.pose.position.z - waypoint_path_.poses.back().pose.position.z) > 1e-4)
    {
      geometry_msgs::msg::PoseStamped pose_stamped;
      pose_stamped.header.frame_id = "odom";
      pose_stamped.header.stamp = stamp;
      pose_stamped.pose = waypoint_.pose;
      waypoint_path_.poses.push_back(pose_stamped);
    }

    auto reply_msg = steelhead_interfaces::msg::Waypoint();
    reply_msg.pose = waypoint_.pose;
    reply_msg.success = waypoint_achieved_;
    reply_msg.type = waypoint_.type;
    reply_msg.distance = waypoint_.distance;
    reply_msg.duration = waypoint_.duration;

    // RCLCPP_INFO(this->get_logger(), "A new waypoint is set. ");
    publisher_->publish(reply_msg);
    publish_visualization();
  }

  void WaypointMarker::publish_visualization()
  {
    const rclcpp::Time stamp = this->now();

    if (goal_pose_publisher_->get_subscription_count() > 0)
    {
      geometry_msgs::msg::PoseStamped goal_pose;
      goal_pose.header.frame_id = "odom";
      goal_pose.header.stamp = stamp;
      goal_pose.pose = waypoint_.pose;
      goal_pose_publisher_->publish(goal_pose);
    }

    if (path_publisher_->get_subscription_count() > 0 && !waypoint_path_.poses.empty())
    {
      waypoint_path_.header.stamp = stamp;
      path_publisher_->publish(waypoint_path_);
    }
  }
} // namespace steelhead_controls

int main(int argc, char * argv[])
{
  try {
    rclcpp::init(argc, argv);
    auto options = rclcpp::NodeOptions();
    rclcpp::spin(std::make_shared<steelhead_controls::WaypointMarker>(options));
    rclcpp::shutdown();
  } catch (rclcpp::exceptions::RCLError const&){} // during testing sometimes throws error
  return 0;
}

