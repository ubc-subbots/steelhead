#include "steelhead_sensors/depth_pose_publisher.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include "tf2/LinearMath/Vector3.hpp"
#include "tf2/exceptions.hpp"


namespace sensors
{


    DepthPosePublisher::DepthPosePublisher()
    : Node("depth_pose_publisher"),
      base_frame_("base_link"),
      odom_frame_("odom"),
      depth_variance_(0.0025),
      depth_offset_(0.0),
      min_valid_depth_(-1.0),
      max_valid_depth_(20.0),
      imu_timeout_sec_(0.5),
      use_ros_time_(true),
      have_imu_(false)
    {
        base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
        odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
        depth_variance_ = this->declare_parameter<double>("depth_variance", 0.0025);
        depth_offset_ = this->declare_parameter<double>("depth_offset", 0.0);
        min_valid_depth_ = this->declare_parameter<double>("min_valid_depth", -1.0);
        max_valid_depth_ = this->declare_parameter<double>("max_valid_depth", 20.0);
        imu_timeout_sec_ = this->declare_parameter<double>("imu_timeout_sec", 0.5);
        use_ros_time_ = this->declare_parameter<bool>("use_ros_time", true);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "drivers/depth/pose", 10);

        pressure_sub_ = this->create_subscription<steelhead_interfaces::msg::PressureSensor>(
            "drivers/pressure_sensor",
            10,
            std::bind(&DepthPosePublisher::pressureCallback, this, std::placeholders::_1));

        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "drivers/imu/out",
            10,
            std::bind(&DepthPosePublisher::imuCallback, this, std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "DepthPosePublisher started (odom_frame=%s, base_frame=%s, depth_variance=%.6f).",
            odom_frame_.c_str(),
            base_frame_.c_str(),
            depth_variance_);
    }


    void DepthPosePublisher::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        latest_imu_ = msg;
        have_imu_ = true;
        last_imu_time_ = this->get_clock()->now();
    }


    void DepthPosePublisher::pressureCallback(
        const steelhead_interfaces::msg::PressureSensor::SharedPtr msg)
    {
        if (!isValidDepth(static_cast<double>(msg->depth)))
        {
            return;
        }

        rclcpp::Time now = this->get_clock()->now();
        double depth_base = static_cast<double>(msg->depth) + depth_offset_;

        if (!msg->header.frame_id.empty() && msg->header.frame_id != base_frame_)
        {
            std::string tf_err;
            if (tf_buffer_->canTransform(
                    base_frame_, msg->header.frame_id, tf2::TimePointZero, &tf_err))
            {
                try
                {
                    auto tf = tf_buffer_->lookupTransform(
                        base_frame_, msg->header.frame_id, tf2::TimePointZero);
                    tf2::Vector3 sensor_offset_base(
                        tf.transform.translation.x,
                        tf.transform.translation.y,
                        tf.transform.translation.z);

                    tf2::Quaternion q_base;
                    tf2::Vector3 sensor_offset_world = sensor_offset_base;
                    if (getFreshBaseOrientation(now, q_base))
                    {
                        sensor_offset_world = tf2::quatRotate(q_base, sensor_offset_base);
                    }
                    // Sensor below base_link has negative offset.z and reads deeper,
                    // so adding sensor_offset_world.z converts sensor depth to base_link.
                    depth_base += sensor_offset_world.z();
                }
                catch (const tf2::TransformException & ex)
                {
                    RCLCPP_WARN_ONCE(
                        this->get_logger(),
                        "Could not transform depth sensor offset from %s to %s: %s",
                        msg->header.frame_id.c_str(),
                        base_frame_.c_str(),
                        ex.what());
                }
            }
            else
            {
                RCLCPP_WARN_ONCE(
                    this->get_logger(),
                    "Waiting for TF %s -> %s for depth lever-arm compensation: %s",
                    msg->header.frame_id.c_str(),
                    base_frame_.c_str(),
                    tf_err.c_str());
            }
        }

        geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
        pose_msg.header.frame_id = odom_frame_;
        pose_msg.header.stamp = use_ros_time_ ? now : rclcpp::Time(msg->header.stamp);
        pose_msg.pose.pose.position.x = 0.0;
        pose_msg.pose.pose.position.y = 0.0;
        pose_msg.pose.pose.position.z = -depth_base;
        pose_msg.pose.pose.orientation.w = 1.0;
        pose_msg.pose.covariance = buildCovariance();

        pose_pub_->publish(pose_msg);
    }


    bool DepthPosePublisher::isValidDepth(double depth) const
    {
        if (!std::isfinite(depth))
        {
            return false;
        }
        return depth >= min_valid_depth_ && depth <= max_valid_depth_;
    }


    bool DepthPosePublisher::getFreshBaseOrientation(
        const rclcpp::Time & now,
        tf2::Quaternion & q_out) const
    {
        if (!have_imu_ || !latest_imu_ || now.nanoseconds() == 0 ||
            last_imu_time_.nanoseconds() == 0)
        {
            return false;
        }

        double age = (now - last_imu_time_).seconds();
        if (age < 0.0 || age > imu_timeout_sec_)
        {
            return false;
        }

        tf2::Quaternion q_sensor(
            latest_imu_->orientation.x,
            latest_imu_->orientation.y,
            latest_imu_->orientation.z,
            latest_imu_->orientation.w);
        if (q_sensor.length2() < 1e-12)
        {
            return false;
        }
        q_sensor.normalize();
        q_out = q_sensor;

        std::string tf_err;
        if (!latest_imu_->header.frame_id.empty() &&
            latest_imu_->header.frame_id != base_frame_ &&
            tf_buffer_->canTransform(
                base_frame_, latest_imu_->header.frame_id, tf2::TimePointZero, &tf_err))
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
                if (q_base_sensor.length2() > 1e-12)
                {
                    q_out = (q_sensor * q_base_sensor.normalized().inverse()).normalized();
                }
            }
            catch (const tf2::TransformException & ex)
            {
                RCLCPP_WARN_ONCE(
                    this->get_logger(),
                    "Could not transform IMU orientation from %s to %s: %s",
                    latest_imu_->header.frame_id.c_str(),
                    base_frame_.c_str(),
                    ex.what());
            }
        }

        return true;
    }


    std::array<double, 36> DepthPosePublisher::buildCovariance() const
    {
        std::array<double, 36> covariance{};
        covariance.fill(0.0);

        covariance[0] = UNUSED_VARIANCE;
        covariance[7] = UNUSED_VARIANCE;
        covariance[14] = std::max(depth_variance_, 1e-6);
        covariance[21] = UNUSED_VARIANCE;
        covariance[28] = UNUSED_VARIANCE;
        covariance[35] = UNUSED_VARIANCE;

        return covariance;
    }


}  // namespace sensors


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sensors::DepthPosePublisher>());
    rclcpp::shutdown();
    return 0;
}
