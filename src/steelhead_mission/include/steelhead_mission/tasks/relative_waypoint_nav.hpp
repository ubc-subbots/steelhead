#ifndef STEELHEAD_MISSION__TASKS__RELATIVE_WAYPOINT_NAV
#define STEELHEAD_MISSION__TASKS__RELATIVE_WAYPOINT_NAV

#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

#include "steelhead_interfaces/msg/waypoint.hpp"


namespace mission
{


    /** Behavior tree action node that navigates relative to the current AUV pose.
     *
     * Transforms body-frame (dx, dy) offsets into the odom frame using the current
     * yaw from filtered odometry, applies dz and dyaw offsets, publishes the goal
     * to waypoint_marker, and waits for completion.
     */
    class RelativeWaypointNav : public BT::StatefulActionNode
    {
        public:


            /** Construct the RelativeWaypointNav action node.
             *
             * @param name XML node instance name.
             * @param config BehaviorTree.CPP node configuration and ports.
             * @param node Shared ROS 2 node used for subscriptions, publishing, and clock access.
             */
            RelativeWaypointNav(
                const std::string & name,
                const BT::NodeConfig & config,
                rclcpp::Node::SharedPtr node);


            /** Declare the input ports accepted by RelativeWaypointNav in mission XMLs.
             *
             * @return List of input ports with default values.
             */
            static BT::PortsList providedPorts();


            /** Latch current odometry, compute the odom-frame target pose, and publish it.
             *
             * @return BT::NodeStatus::RUNNING on success, or BT::NodeStatus::FAILURE if
             *         odometry is unavailable or degenerate.
             */
            BT::NodeStatus onStart() override;


            /** Monitor waypoint_marker completion and retry publishing until acknowledged.
             *
             * @return BT::NodeStatus::RUNNING while navigating/holding, or
             *         BT::NodeStatus::SUCCESS when waypoint_marker reports success.
             */
            BT::NodeStatus onRunning() override;


            /** Command a zero-duration STABILIZE waypoint at current odometry when halted.
             */
            void onHalted() override;


        private:


            /** Cache the latest current goal status from waypoint_marker.
             *
             * @param msg Latest Waypoint message published on current_goal.
             */
            void currentGoalCallback(
                const steelhead_interfaces::msg::Waypoint::SharedPtr msg);


            /** Cache the latest filtered odometry state of the AUV.
             *
             * @param msg Latest Odometry message from UKF.
             */
            void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);


            /** Compute the odom-frame target from latest odometry and publish it.
             *
             * @return True if computed and published, false on degenerate quaternion.
             */
            bool latchAndPublishGoal();


            /** Construct a Waypoint message from the computed target pose.
             *
             * @return Populated Waypoint message ready to publish to waypoint_marker.
             */
            steelhead_interfaces::msg::Waypoint buildTargetWaypoint() const;


            /** Check whether a current_goal message matches the active target waypoint.
             *
             * @param goal Waypoint status message from waypoint_marker.
             * @return True if pose, type, and duration match target_waypoint_.
             */
            bool matchesTargetWaypoint(
                const steelhead_interfaces::msg::Waypoint & goal) const;


            static constexpr double PUBLISH_RETRY_PERIOD_SEC = 0.5;
            static constexpr double ODOM_WAIT_TIMEOUT_SEC = 2.0;

            rclcpp::Node::SharedPtr node_;
            rclcpp::Publisher<steelhead_interfaces::msg::Waypoint>::SharedPtr waypoint_set_pub_;
            rclcpp::Subscription<steelhead_interfaces::msg::Waypoint>::SharedPtr current_goal_sub_;
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

            steelhead_interfaces::msg::Waypoint::SharedPtr latest_goal_;
            nav_msgs::msg::Odometry::SharedPtr latest_odom_;

            double dx_;
            double dy_;
            double dz_;
            double dyaw_;
            double target_x_;
            double target_y_;
            double target_z_;
            double target_yaw_;
            double pos_tolerance_;
            double angle_tolerance_;
            double duration_;
            uint8_t waypoint_type_;

            steelhead_interfaces::msg::Waypoint target_waypoint_;
            rclcpp::Time last_publish_time_;
            std::chrono::steady_clock::time_point wait_start_time_;
            bool goal_published_;
            bool goal_acknowledged_;
    };


} // namespace mission

#endif  //STEELHEAD_MISSION__TASKS__RELATIVE_WAYPOINT_NAV
