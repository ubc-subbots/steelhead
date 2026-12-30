#include "steelhead_mission/tasks/simple_waypoint_nav.hpp"

using std::placeholders::_1;

namespace mission
{


    SimpleWaypointNav::SimpleWaypointNav(
        const std::string & name,
        const BT::NodeConfig & config,
        rclcpp::Node::SharedPtr node)
    : BT::StatefulActionNode(name, config),
      node_(node),
      target_x_(0.0),
      target_y_(0.0),
      target_z_(0.0),
      target_roll_(0.0),
      target_pitch_(0.0),
      target_yaw_(0.0),
      pos_tolerance_(0.2),
      angle_tolerance_(0.1),
      duration_(0.0),
      waypoint_type_(steelhead_interfaces::msg::Waypoint::PASSTHROUGH),
      keep_xy_(false),
      keep_depth_(false),
      keep_yaw_(false),
      goal_published_(false),
      goal_acknowledged_(false)
    {
        waypoint_set_pub_ = node_->create_publisher<steelhead_interfaces::msg::Waypoint>(
            "controls/waypoint_marker/set", 10
        );

        current_goal_sub_ = node_->create_subscription<steelhead_interfaces::msg::Waypoint>(
            "controls/waypoint_marker/current_goal", 10,
            std::bind(&SimpleWaypointNav::currentGoalCallback, this, _1)
        );

        odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            "controls/ukf/odometry/filtered", 10,
            std::bind(&SimpleWaypointNav::odometryCallback, this, _1)
        );
    }


    BT::PortsList SimpleWaypointNav::providedPorts()
    {
        return {
            BT::InputPort<double>("x", 0.0, "Target X position (m)"),
            BT::InputPort<double>("y", 0.0, "Target Y position (m)"),
            BT::InputPort<double>("z", 0.0, "Target Z position (m)"),
            BT::InputPort<double>("roll", 0.0, "Target roll orientation (rad)"),
            BT::InputPort<double>("pitch", 0.0, "Target pitch orientation (rad)"),
            BT::InputPort<double>("yaw", 0.0, "Target yaw orientation (rad)"),
            BT::InputPort<bool>(
                "keep_xy",
                false,
                "Latch target X and Y from current odometry instead of ports x and y"),
            BT::InputPort<bool>(
                "keep_depth",
                false,
                "Latch target Z from current odometry instead of port z"),
            BT::InputPort<bool>(
                "keep_yaw",
                false,
                "Latch target yaw from current odometry instead of port yaw"),
            BT::InputPort<double>("pos_tolerance", 0.2, "Tolerable position distance from target (m)"),
            BT::InputPort<double>("angle_tolerance", 0.1, "Tolerable orientation error from target (rad)"),
            BT::InputPort<double>(
                "duration",
                0.0,
                "Duration to hold at target (s); >0 uses STABILIZE (type 0), <=0 or omitted uses PASSTHROUGH (type 1)")
        };
    }


    BT::NodeStatus SimpleWaypointNav::onStart()
    {
        target_x_ = 0.0;
        target_y_ = 0.0;
        target_z_ = 0.0;
        target_roll_ = 0.0;
        target_pitch_ = 0.0;
        target_yaw_ = 0.0;
        pos_tolerance_ = 0.2;
        angle_tolerance_ = 0.1;
        duration_ = 0.0;

        getInput("x", target_x_);
        getInput("y", target_y_);
        getInput("z", target_z_);
        getInput("roll", target_roll_);
        getInput("pitch", target_pitch_);
        getInput("yaw", target_yaw_);
        getInput("pos_tolerance", pos_tolerance_);
        getInput("angle_tolerance", angle_tolerance_);
        getInput("duration", duration_);

        keep_xy_ = false;
        keep_depth_ = false;
        keep_yaw_ = false;
        getInput("keep_xy", keep_xy_);
        getInput("keep_depth", keep_depth_);
        getInput("keep_yaw", keep_yaw_);

        if (duration_ > 0.0)
        {
            waypoint_type_ = steelhead_interfaces::msg::Waypoint::STABILIZE;
        }
        else
        {
            duration_ = 0.0;
            waypoint_type_ = steelhead_interfaces::msg::Waypoint::PASSTHROUGH;
        }

        latest_goal_.reset();
        goal_published_ = false;
        goal_acknowledged_ = false;
        wait_start_time_ = std::chrono::steady_clock::now();

        if ((keep_xy_ || keep_depth_ || keep_yaw_) && !latest_odom_)
        {
            RCLCPP_INFO(
                node_->get_logger(),
                "[SimpleWaypointNav] '%s' waiting for odometry before latching target.",
                this->name().c_str()
            );
            return BT::NodeStatus::RUNNING;
        }

        if (!latchAndPublishGoal())
        {
            return BT::NodeStatus::FAILURE;
        }

        return BT::NodeStatus::RUNNING;
    }


    bool SimpleWaypointNav::latchAndPublishGoal()
    {
        if (keep_xy_ || keep_depth_ || keep_yaw_)
        {
            if (!latest_odom_)
            {
                return false;
            }

            if (keep_xy_)
            {
                target_x_ = latest_odom_->pose.pose.position.x;
                target_y_ = latest_odom_->pose.pose.position.y;
            }

            if (keep_depth_)
            {
                target_z_ = latest_odom_->pose.pose.position.z;
            }

            if (keep_yaw_)
            {
                const auto & oq = latest_odom_->pose.pose.orientation;
                tf2::Quaternion q(oq.x, oq.y, oq.z, oq.w);
                if (q.length2() < 1e-12)
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "[SimpleWaypointNav] '%s' received degenerate odometry quaternion.",
                        this->name().c_str()
                    );
                    return false;
                }
                q.normalize();
                double cur_roll = 0.0;
                double cur_pitch = 0.0;
                double cur_yaw = 0.0;
                tf2::Matrix3x3(q).getRPY(cur_roll, cur_pitch, cur_yaw);
                target_yaw_ = cur_yaw;
            }
        }

        target_waypoint_ = buildTargetWaypoint();
        last_publish_time_ = node_->now();
        goal_published_ = true;
        waypoint_set_pub_->publish(target_waypoint_);

        RCLCPP_INFO(
            node_->get_logger(),
            "[SimpleWaypointNav] '%s' started -> target=(%.2f, %.2f, %.2f), yaw=%.2f, type=%u, duration=%.1f s",
            this->name().c_str(),
            target_x_,
            target_y_,
            target_z_,
            target_yaw_,
            static_cast<unsigned>(waypoint_type_),
            duration_
        );

        return true;
    }


    BT::NodeStatus SimpleWaypointNav::onRunning()
    {
        if (!goal_published_)
        {
            if (!latest_odom_)
            {
                const double elapsed = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - wait_start_time_).count();
                if (elapsed >= ODOM_WAIT_TIMEOUT_SEC)
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "[SimpleWaypointNav] '%s' timed out waiting for odometry.",
                        this->name().c_str()
                    );
                    return BT::NodeStatus::FAILURE;
                }
                return BT::NodeStatus::RUNNING;
            }

            if (!latchAndPublishGoal())
            {
                return BT::NodeStatus::FAILURE;
            }
        }

        if (latest_goal_ && matchesTargetWaypoint(*latest_goal_))
        {
            goal_acknowledged_ = true;
            if (latest_goal_->success)
            {
                RCLCPP_INFO(
                    node_->get_logger(),
                    "[SimpleWaypointNav] '%s' reached target (%.2f, %.2f, %.2f).",
                    this->name().c_str(),
                    target_x_,
                    target_y_,
                    target_z_
                );
                return BT::NodeStatus::SUCCESS;
            }
        }

        if (!goal_acknowledged_ &&
            (node_->now() - last_publish_time_).seconds() >= PUBLISH_RETRY_PERIOD_SEC)
        {
            waypoint_set_pub_->publish(target_waypoint_);
            last_publish_time_ = node_->now();
        }

        return BT::NodeStatus::RUNNING;
    }


    void SimpleWaypointNav::onHalted()
    {
        RCLCPP_WARN(
            node_->get_logger(),
            "[SimpleWaypointNav] '%s' halted.",
            this->name().c_str()
        );

        if (latest_odom_)
        {
            auto hold_wp = steelhead_interfaces::msg::Waypoint();
            hold_wp.pose = latest_odom_->pose.pose;
            hold_wp.type = steelhead_interfaces::msg::Waypoint::STABILIZE;
            hold_wp.duration = 0.0f;
            hold_wp.success = false;
            hold_wp.distance.position.x = 0.2;
            hold_wp.distance.position.y = 0.2;
            hold_wp.distance.position.z = 0.2;

            tf2::Quaternion dq;
            dq.setRPY(0.1, 0.1, 0.1);
            dq.normalize();
            hold_wp.distance.orientation.x = dq.x();
            hold_wp.distance.orientation.y = dq.y();
            hold_wp.distance.orientation.z = dq.z();
            hold_wp.distance.orientation.w = dq.w();

            waypoint_set_pub_->publish(hold_wp);
        }
    }


    void SimpleWaypointNav::currentGoalCallback(
        const steelhead_interfaces::msg::Waypoint::SharedPtr msg)
    {
        latest_goal_ = msg;
    }


    void SimpleWaypointNav::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        latest_odom_ = msg;
    }


    steelhead_interfaces::msg::Waypoint SimpleWaypointNav::buildTargetWaypoint() const
    {
        auto wp = steelhead_interfaces::msg::Waypoint();
        wp.pose.position.x = target_x_;
        wp.pose.position.y = target_y_;
        wp.pose.position.z = target_z_;

        tf2::Quaternion q;
        q.setRPY(target_roll_, target_pitch_, target_yaw_);
        q.normalize();
        wp.pose.orientation.x = q.x();
        wp.pose.orientation.y = q.y();
        wp.pose.orientation.z = q.z();
        wp.pose.orientation.w = q.w();

        wp.distance.position.x = pos_tolerance_;
        wp.distance.position.y = pos_tolerance_;
        wp.distance.position.z = pos_tolerance_;

        tf2::Quaternion dq;
        dq.setRPY(angle_tolerance_, angle_tolerance_, angle_tolerance_);
        dq.normalize();
        wp.distance.orientation.x = dq.x();
        wp.distance.orientation.y = dq.y();
        wp.distance.orientation.z = dq.z();
        wp.distance.orientation.w = dq.w();

        wp.type = waypoint_type_;
        wp.duration = static_cast<float>(duration_);
        wp.success = false;
        return wp;
    }


    bool SimpleWaypointNav::matchesTargetWaypoint(
        const steelhead_interfaces::msg::Waypoint & goal) const
    {
        if (std::fabs(goal.pose.position.x - target_waypoint_.pose.position.x) >= 1e-3 ||
            std::fabs(goal.pose.position.y - target_waypoint_.pose.position.y) >= 1e-3 ||
            std::fabs(goal.pose.position.z - target_waypoint_.pose.position.z) >= 1e-3)
        {
            return false;
        }

        if (goal.type != target_waypoint_.type ||
            std::fabs(goal.duration - target_waypoint_.duration) >= 1e-3)
        {
            return false;
        }

        tf2::Quaternion qa(
            goal.pose.orientation.x,
            goal.pose.orientation.y,
            goal.pose.orientation.z,
            goal.pose.orientation.w);
        tf2::Quaternion qb(
            target_waypoint_.pose.orientation.x,
            target_waypoint_.pose.orientation.y,
            target_waypoint_.pose.orientation.z,
            target_waypoint_.pose.orientation.w);

        if (qa.length2() < 1e-12 || qb.length2() < 1e-12)
        {
            return false;
        }
        qa.normalize();
        qb.normalize();

        return std::fabs(qa.dot(qb)) > 1.0 - 1e-3;
    }


} // namespace mission
