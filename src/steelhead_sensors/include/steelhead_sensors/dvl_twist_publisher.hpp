#ifndef STEELHEAD_SENSORS__DVL_TWIST_PUBLISHER
#define STEELHEAD_SENSORS__DVL_TWIST_PUBLISHER

#include <array>
#include <cmath>

#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "marine_acoustic_msgs/msg/dvl.hpp"
#include "rclcpp/rclcpp.hpp"


namespace sensors
{


    class DvlTwistPublisher : public rclcpp::Node
    {
        public:


            /** Construct the DVL twist adapter node. */
            DvlTwistPublisher();


        private:


            /** Validate a DVL velocity report and republish it as a twist message.
             *
             * @param msg Incoming bottom-track DVL report.
             */
            void velocityReportCallback(const marine_acoustic_msgs::msg::Dvl::SharedPtr msg);


            /** Check whether a DVL report has valid lock, finite velocity, and good variance.
             *
             * @param msg Incoming bottom-track DVL report.
             * @return True if the report should be published, false otherwise.
             */
            bool isValidReport(const marine_acoustic_msgs::msg::Dvl & msg) const;


            /** Map a row-major 3x3 velocity covariance into a 6x6 twist covariance array.
             *
             * @param velocity_covar Row-major 3x3 linear velocity covariance.
             * @return Row-major 6x6 covariance array for TwistWithCovarianceStamped.
             */
            std::array<double, 36> buildCovariance(
                const std::array<double, 9> & velocity_covar) const;


            int min_good_beams_;
            double max_velocity_variance_;
            double min_velocity_variance_;
            bool use_ros_time_;

            rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_pub_;
            rclcpp::Subscription<marine_acoustic_msgs::msg::Dvl>::SharedPtr dvl_sub_;
    };


}  // namespace sensors

#endif  // STEELHEAD_SENSORS__DVL_TWIST_PUBLISHER
