#ifndef STEELHEAD_CONTROLS__CONTROL_MUX
#define STEELHEAD_CONTROLS__CONTROL_MUX

#include <cstdint>
#include <string>

#include "geometry_msgs/msg/wrench.hpp"
#include "rclcpp/rclcpp.hpp"

#include "steelhead_interfaces/msg/control_mode.hpp"


namespace steelhead_controls
{


    /** Arbitrates wrench commands from manual, assisted, and autonomous sources.
     *
     * Acts as the sole publisher to input_forces upstream of thrust_allocator.
     * Publishes a zero wrench immediately on mode transitions, in ESTOP, and
     * when the active command source exceeds command_timeout_sec.
     */
    class ControlMux : public rclcpp::Node
    {
        public:


            /** Construct the ControlMux node and configure pubs/subs/watchdog.
             *
             * @param options ROS 2 node options.
             */
            explicit ControlMux(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());


        private:


            /** Handle control mode switch requests.
             *
             * @param msg Requested control mode.
             */
            void modeCallback(const steelhead_interfaces::msg::ControlMode::SharedPtr msg);


            /** Forward a wrench message if the active mode permits this source.
             *
             * @param msg Incoming wrench command.
             * @param source_mode ControlMode constant identifying the source.
             */
            void wrenchCallback(
                const geometry_msgs::msg::Wrench::SharedPtr msg,
                uint8_t source_mode);


            /** Forward unified pid_controller output in ASSISTED or AUTO modes.
             *
             * @param msg Incoming PID wrench command.
             */
            void pidWrenchCallback(const geometry_msgs::msg::Wrench::SharedPtr msg);


            /** Periodic watchdog enforcing ESTOP and active-source timeouts. */
            void watchdogCallback();


            /** Publish a zero wrench to input_forces. */
            void publishZeroWrench();


            /** Publish the current active_mode with transient_local QoS. */
            void publishActiveMode();


            /** Replace any non-finite wrench component with 0.0.
             *
             * @param wrench Wrench message to sanitize in place.
             */
            static void sanitizeWrench(geometry_msgs::msg::Wrench & wrench);


            /** Convert a ControlMode constant to a readable string.
             *
             * @param mode ControlMode constant.
             * @return Mode name string.
             */
            static const char * modeToString(uint8_t mode);


            uint8_t active_mode_;
            double command_timeout_sec_;
            double watchdog_rate_hz_;
            bool has_active_cmd_;
            bool timed_out_;
            rclcpp::Time last_active_cmd_time_;

            rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr output_pub_;
            rclcpp::Publisher<steelhead_interfaces::msg::ControlMode>::SharedPtr active_mode_pub_;

            rclcpp::Subscription<steelhead_interfaces::msg::ControlMode>::SharedPtr mode_sub_;
            rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr manual_sub_;
            rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr assisted_sub_;
            rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr auto_sub_;
            rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr pid_sub_;

            rclcpp::TimerBase::SharedPtr watchdog_timer_;
    };


} // namespace steelhead_controls

#endif  //STEELHEAD_CONTROLS__CONTROL_MUX
