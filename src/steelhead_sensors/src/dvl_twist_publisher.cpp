#include "steelhead_sensors/dvl_twist_publisher.hpp"

#include <algorithm>
#include <functional>
#include <memory>


namespace sensors
{


    DvlTwistPublisher::DvlTwistPublisher()
    : Node("dvl_twist_publisher")
    {
        min_good_beams_ = this->declare_parameter<int>("min_good_beams", 3);
        max_velocity_variance_ = this->declare_parameter<double>("max_velocity_variance", 1.0);
        min_velocity_variance_ = this->declare_parameter<double>("min_velocity_variance", 1e-4);
        use_ros_time_ = this->declare_parameter<bool>("use_ros_time", true);

        twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
            "twist", 10);
        dvl_sub_ = this->create_subscription<marine_acoustic_msgs::msg::Dvl>(
            "velocity_report",
            10,
            std::bind(&DvlTwistPublisher::velocityReportCallback, this, std::placeholders::_1));
    }


    void DvlTwistPublisher::velocityReportCallback(
        const marine_acoustic_msgs::msg::Dvl::SharedPtr msg)
    {
        if (!isValidReport(*msg))
        {
            return;
        }

        geometry_msgs::msg::TwistWithCovarianceStamped twist_msg;
        twist_msg.header.frame_id = msg->header.frame_id.empty() ? "dvl_link" : msg->header.frame_id;
        twist_msg.header.stamp =
            use_ros_time_ ? this->get_clock()->now() : rclcpp::Time(msg->header.stamp);
        twist_msg.twist.twist.linear = msg->velocity;
        twist_msg.twist.covariance = buildCovariance(msg->velocity_covar);

        twist_pub_->publish(twist_msg);
    }


    bool DvlTwistPublisher::isValidReport(const marine_acoustic_msgs::msg::Dvl & msg) const
    {
        if (!msg.beam_velocities_valid)
        {
            return false;
        }

        if (static_cast<int>(msg.num_good_beams) < min_good_beams_)
        {
            return false;
        }

        if (!std::isfinite(msg.velocity.x) || !std::isfinite(msg.velocity.y) ||
            !std::isfinite(msg.velocity.z))
        {
            return false;
        }

        for (double val : msg.velocity_covar)
        {
            if (!std::isfinite(val))
            {
                return false;
            }
        }

        for (std::size_t diag_idx : {0UL, 4UL, 8UL})
        {
            double variance = msg.velocity_covar[diag_idx];
            if (variance < 0.0)
            {
                return false;
            }
            if (max_velocity_variance_ > 0.0 && variance > max_velocity_variance_)
            {
                return false;
            }
        }

        return true;
    }


    std::array<double, 36> DvlTwistPublisher::buildCovariance(
        const std::array<double, 9> & velocity_covar) const
    {
        std::array<double, 36> covariance{};
        covariance.fill(0.0);

        for (std::size_t row = 0; row < 3; ++row)
        {
            for (std::size_t col = 0; col < 3; ++col)
            {
                covariance[row * 6 + col] = velocity_covar[row * 3 + col];
            }
        }

        for (std::size_t diag_idx : {0UL, 7UL, 14UL})
        {
            covariance[diag_idx] = std::max(covariance[diag_idx], min_velocity_variance_);
        }

        covariance[21] = -1.0;
        covariance[28] = -1.0;
        covariance[35] = -1.0;

        return covariance;
    }


}  // namespace sensors


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sensors::DvlTwistPublisher>());
    rclcpp::shutdown();
    return 0;
}
