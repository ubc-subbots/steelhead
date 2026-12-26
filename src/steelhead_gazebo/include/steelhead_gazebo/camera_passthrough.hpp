#ifndef STEELHEAD_GAZEBO__CAMERA_PASSTHROUGH
#define STEELHEAD_GAZEBO__CAMERA_PASSTHROUGH

#include <memory>

#include "message_filters/subscriber.hpp"
#include "message_filters/sync_policies/approximate_time.hpp"
#include "message_filters/synchronizer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace steelhead_gazebo
{

class CameraPassthrough : public rclcpp::Node
{
public:
    explicit CameraPassthrough(const rclcpp::NodeOptions & options);

private:
    using Image = sensor_msgs::msg::Image;
    using SyncPolicy =
        message_filters::sync_policies::ApproximateTime<Image, Image>;
    using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

    void imageCallback(Image::ConstSharedPtr image_msg);

    void syncedImageCallback(
        const Image::ConstSharedPtr & image_msg,
        const Image::ConstSharedPtr & depth_msg);

    void processImage(
        const Image::ConstSharedPtr & image_msg,
        const Image::ConstSharedPtr & depth_msg);

    double red_gain_;
    double green_gain_;
    double blue_gain_;
    double blur_near_m_;
    double blur_far_m_;
    int max_blur_radius_;

    rclcpp::Publisher<Image>::SharedPtr image_pub_;
    rclcpp::Subscription<Image>::SharedPtr image_sub_;

    message_filters::Subscriber<Image> synced_rgb_sub_;
    message_filters::Subscriber<Image> synced_depth_sub_;
    std::shared_ptr<Synchronizer> synchronizer_;
};

}  // namespace steelhead_gazebo

#endif  // STEELHEAD_GAZEBO__CAMERA_PASSTHROUGH
