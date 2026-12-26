#ifndef STEELHEAD_GAZEBO__HYDROPHONE_SENSOR
#define STEELHEAD_GAZEBO__HYDROPHONE_SENSOR

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "gz/msgs/pose_v.pb.h"
#include "gz/transport/Node.hh"

#include <steelhead_interfaces/msg/hydrophone_feedback.hpp>
#include <steelhead_interfaces/msg/pinger_angle.hpp>

#include <unordered_map>
#include <string>



namespace steelhead_gazebo
{      

    class HydrophoneSensor : public rclcpp::Node
    {

    public:

        explicit HydrophoneSensor(const rclcpp::NodeOptions & options);

    private:

        /**
         * Uses the robot gazebo position to calculate the relative
         * angle of the pingers to the robot and publishes to a ros2 topic.
         */
        
        rclcpp::Publisher<steelhead_interfaces::msg::HydrophoneFeedback>::SharedPtr publisher_;  
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr robot_pose_sub_; 
        gz::transport::Node gz_node_;

        // Robot position
        double robot_x_ = 0.0;
        double robot_y_ = 0.0;
        double robot_yaw_ = 0.0;

        struct PingerPosition {
            double x;
            double y;
        };
        std::unordered_map<std::string, PingerPosition> pingers_;

        void robot_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
        void pinger_callback(const gz::msgs::Pose_V & msg);

        void calculate_relative_position();

    };
    
} 

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(steelhead_gazebo::HydrophoneSensor)

#endif
