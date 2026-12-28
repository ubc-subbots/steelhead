#ifndef STEELHEAD_MISSION__MISSION_RUNNER
#define STEELHEAD_MISSION__MISSION_RUNNER

#include <chrono>
#include <cstdint>
#include <memory>
#include <set>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "steelhead_interfaces/msg/control_mode.hpp"
#include "steelhead_interfaces/msg/hover_adjustment.hpp"


namespace mission
{


    /** BehaviorTree.CPP v4 mission runner node for the Steelhead AUV.
     *
     * Loads a behavior tree XML file, registers all task nodes in steelhead_mission,
     * ticks the tree at a fixed rate, streams live status to Groot2, and publishes
     * a string status topic. 
     */
    class MissionRunner : public rclcpp::Node
    {
        public:


            /** Construct the MissionRunner node and declare parameters.
             *
             * @param options ROS 2 node options.
             */
            explicit MissionRunner(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());


            /** Register task nodes, load the configured XML tree, and run the tick loop.
             *
             * Must be called after the MissionRunner is owned by a std::shared_ptr so
             * shared_from_this() can be passed to registered BehaviorTree.CPP nodes.
             *
             * @return 0 if the tree finished with SUCCESS, 1 otherwise.
             */
            int run();


        private:


            /** Resolve the configured mission_file parameter to a filesystem path.
             *
             * Absolute or existing paths are used directly; bare filenames are resolved
             * inside the steelhead_mission share/missions directory.
             *
             * @param mission_file Parameter value.
             * @return Resolved filesystem path to the XML file.
             */
            std::string resolveMissionPath(const std::string & mission_file) const;


            /** Run in reactive server mode, waiting for task triggers and handling preemption.
             *
             * @param xml_path Resolved path to the XML file defining selectable trees.
             * @return 0 on clean shutdown, 1 if loading the XML file failed.
             */
            int runReactive(const std::string & xml_path);


            /** Handle incoming reactive task trigger or abort requests.
             *
             * @param msg Task ID string, or empty/"abort" to halt and return to ASSISTED.
             */
            void taskCallback(const std_msgs::msg::String::SharedPtr msg);


            /** Track active mode from control_mux and preempt running tasks when leaving AUTO.
             *
             * @param msg Active control mode published by control_mux.
             */
            void activeModeCallback(
                const steelhead_interfaces::msg::ControlMode::SharedPtr msg);


            /** Instantiate and attach loggers to a registered tree by ID.
             *
             * @param task_id Registered BehaviorTree ID to start.
             * @return True if the tree started successfully, false otherwise.
             */
            bool startTaskTree(const std::string & task_id);


            /** Halt any active tree, detach loggers, and publish a zero hover adjustment.
             *
             * @param preempted True if stopped due to abort/override rather than completion.
             */
            void stopActiveTree(bool preempted);


            /** Publish a control mode request to controls/mode.
             *
             * @param mode ControlMode constant to request.
             */
            void publishMode(uint8_t mode);


            /** Collect the names of all currently RUNNING leaf nodes in the tree.
             *
             * @return Formatted string describing the active behavior tree node(s).
             */
            std::string formatActiveStatus(BT::NodeStatus root_status) const;


            /** Publish the current tree status to mission/state.
             *
             * @param status_text Human-readable status string.
             */
            void publishStatus(const std::string & status_text);


            void publishZeroWrench();


            std::string mission_file_;
            double tick_rate_hz_;
            int groot_port_;
            bool reactive_mode_;
            double mode_ack_timeout_sec_;

            BT::BehaviorTreeFactory factory_;
            BT::Tree tree_;
            std::unique_ptr<BT::StdCoutLogger> cout_logger_;
            std::unique_ptr<BT::Groot2Publisher> groot_publisher_;

            std::set<std::string> registered_tree_ids_;
            std::string pending_task_;
            std::string active_task_;
            std::string last_status_text_;
            bool tree_active_;
            uint8_t active_mode_;
            bool has_active_mode_;
            std::chrono::steady_clock::time_point mode_request_time_;

            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
            rclcpp::Publisher<steelhead_interfaces::msg::HoverAdjustment>::SharedPtr hover_adjust_pub_;
            rclcpp::Publisher<steelhead_interfaces::msg::ControlMode>::SharedPtr mode_pub_;
            rclcpp::Subscription<std_msgs::msg::String>::SharedPtr task_sub_;
            rclcpp::Subscription<steelhead_interfaces::msg::ControlMode>::SharedPtr active_mode_sub_;
    };


} // namespace mission

#endif  //STEELHEAD_MISSION__MISSION_RUNNER
