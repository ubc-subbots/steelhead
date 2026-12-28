#include "steelhead_gazebo/camera_passthrough.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "cv_bridge/cv_bridge.hpp"
#include "sensor_msgs/image_encodings.hpp"

namespace steelhead_gazebo
{
namespace
{

// Preserve sharp near pixels. For each farther pixel, choose an averaging
// radius from that pixel's depth. The integral image makes each sum cheap.
cv::Mat applyDepthBlur(
    const cv::Mat & rgb, const cv::Mat & depth,
    double near_m, double far_m, int max_radius)
{
    cv::Mat sums;
    cv::integral(rgb, sums, CV_64F);

    cv::Mat output = rgb.clone();
    const double radius_per_metre = max_radius / (far_m - near_m);

    for (int y = 0; y < rgb.rows; ++y)
    {
        const float * depth_row = depth.ptr<float>(y);
        cv::Vec3b * out_row = output.ptr<cv::Vec3b>(y);

        for (int x = 0; x < rgb.cols; ++x)
        {
            const double z = depth_row[x];
            if (!std::isfinite(z) || z <= near_m)
            {
                continue;
            }

            const int radius = z >= far_m
                ? max_radius
                : static_cast<int>(std::lround((z - near_m) * radius_per_metre));

            if (radius == 0)
            {
                continue;
            }

            const int x0 = std::max(0, x - radius);
            const int y0 = std::max(0, y - radius);
            const int x1 = std::min(rgb.cols, x + radius + 1);
            const int y1 = std::min(rgb.rows, y + radius + 1);

            const auto * top = sums.ptr<cv::Vec3d>(y0);
            const auto * bottom = sums.ptr<cv::Vec3d>(y1);
            const cv::Vec3d total =
                bottom[x1] - bottom[x0] - top[x1] + top[x0];
            const int count = (x1 - x0) * (y1 - y0);

            for (int c = 0; c < 3; ++c)
            {
                out_row[x][c] = cv::saturate_cast<unsigned char>(total[c] / count);
            }
        }
    }

    return output;
}

// Blend toward the background water colour as distance increases.
// The input is explicitly RGB8, so channel order here is R, G, B.
void applyDepthHaze(
    cv::Mat & rgb, const cv::Mat & depth, float beta, const cv::Vec3f & water)
{
    for (int y = 0; y < rgb.rows; ++y)
    {
        const float * depth_row = depth.ptr<float>(y);
        auto * pixels = rgb.ptr<cv::Vec3b>(y);

        for (int x = 0; x < rgb.cols; ++x)
        {
            const float z = depth_row[x];

            // A missing depth is not evidence of a distant object.
            if (!std::isfinite(z) || z <= 0.0f)
            {
                continue;
            }

            const float transmission = std::exp(-beta * z);
            for (int c = 0; c < 3; ++c)
            {
                const float value =
                    water[c] + transmission * (pixels[x][c] - water[c]);
                pixels[x][c] = cv::saturate_cast<unsigned char>(value);
            }
        }
    }
}

}  // namespace

CameraPassthrough::CameraPassthrough(const rclcpp::NodeOptions & options)
: Node("camera_passthrough", options)
{
    const auto input_topic = declare_parameter<std::string>("input_topic", "");
    const auto output_topic = declare_parameter<std::string>("output_topic", "");
    const auto depth_topic = declare_parameter<std::string>("depth_topic", "");

    if (input_topic.empty() || output_topic.empty() || input_topic == output_topic)
    {
        throw std::invalid_argument(
            "input_topic and output_topic must be non-empty and different");
    }
    if (!depth_topic.empty() &&
        (depth_topic == input_topic || depth_topic == output_topic))
    {
        throw std::invalid_argument("depth_topic must differ from both RGB topics");
    }

    red_gain_ = declare_parameter<double>("red_gain", 0.5);
    green_gain_ = declare_parameter<double>("green_gain", 1.0);
    blue_gain_ = declare_parameter<double>("blue_gain", 1.0);

    const auto valid_gain = [](double gain) {
        return std::isfinite(gain) && gain >= 0.0 && gain <= 1.0;
    };
    if (!valid_gain(red_gain_) || !valid_gain(green_gain_) || !valid_gain(blue_gain_))
    {
        throw std::invalid_argument("RGB gains must be finite and between 0 and 1");
    }

    // Brightness scale, like a camera exposing longer; 1.0 changes nothing.
    const double exposure = declare_parameter<double>("exposure", 1.0);
    if (!std::isfinite(exposure) || exposure <= 0.0 || exposure > 4.0)
    {
        throw std::invalid_argument("exposure must be above 0 and at most 4");
    }

    blur_near_m_ = declare_parameter<double>("blur_near_m", 1.0);
    blur_far_m_ = declare_parameter<double>("blur_far_m", 6.0);
    const auto radius = declare_parameter<std::int64_t>("max_blur_radius", 4);

    if (!std::isfinite(blur_near_m_) || !std::isfinite(blur_far_m_) ||
        blur_near_m_ < 0.0 || blur_far_m_ <= blur_near_m_)
    {
        throw std::invalid_argument("Require 0 <= blur_near_m < blur_far_m");
    }
    if (radius < 0 || radius > 32)
    {
        throw std::invalid_argument("max_blur_radius must be between 0 and 32");
    }
    max_blur_radius_ = static_cast<int>(radius);

    // Default off: existing launches keep the previous appearance.
    const double beta = declare_parameter<double>("haze_beta", 0.0);

    // Preview colour, not a measured pool calibration.
    const auto water_r = declare_parameter<std::int64_t>("water_red", 12);
    const auto water_g = declare_parameter<std::int64_t>("water_green", 75);
    const auto water_b = declare_parameter<std::int64_t>("water_blue", 125);

    const auto valid_channel = [](std::int64_t v) { return v >= 0 && v <= 255; };
    if (!std::isfinite(beta) || beta < 0.0 ||
        !valid_channel(water_r) || !valid_channel(water_g) || !valid_channel(water_b))
    {
        throw std::invalid_argument(
            "haze_beta must be finite and nonnegative; water RGB must be 0..255");
    }

    const auto image_qos = rclcpp::QoS(10).reliable();
    image_pub_ = create_publisher<Image>(output_topic, image_qos);

    if (depth_topic.empty())
    {
        image_sub_ = create_subscription<Image>(
            input_topic, image_qos,
            std::bind(&CameraPassthrough::imageCallback, this, std::placeholders::_1));
    }
    else
    {
        synced_rgb_sub_.subscribe(this, input_topic, image_qos);
        synced_depth_sub_.subscribe(this, depth_topic, image_qos);

        synchronizer_ = std::make_shared<Synchronizer>(
            SyncPolicy(10), synced_rgb_sub_, synced_depth_sub_);
        synchronizer_->setMaxIntervalDuration(
            rclcpp::Duration::from_seconds(0.009));
        synchronizer_->registerCallback(
            std::bind(&CameraPassthrough::syncedImageCallback, this,
                      std::placeholders::_1, std::placeholders::_2));
    }

    RCLCPP_INFO(
        get_logger(), "RGB: %s -> %s | depth: %s",
        input_topic.c_str(), output_topic.c_str(),
        depth_topic.empty() ? "disabled" : depth_topic.c_str());

    if (!depth_topic.empty())
    {
        RCLCPP_INFO(
            get_logger(),
            "Depth blur: %.2f to %.2f m, radius %d px | haze beta: %.3f /m",
            blur_near_m_, blur_far_m_, max_blur_radius_, beta);
    }
}

void CameraPassthrough::imageCallback(Image::ConstSharedPtr image_msg)
{
    processImage(image_msg, nullptr);
}

void CameraPassthrough::syncedImageCallback(
    const Image::ConstSharedPtr & image_msg,
    const Image::ConstSharedPtr & depth_msg)
{
    processImage(image_msg, depth_msg);
}

void CameraPassthrough::processImage(
    const Image::ConstSharedPtr & image_msg,
    const Image::ConstSharedPtr & depth_msg)
{
    try
    {
        auto rgb = cv_bridge::toCvCopy(
            image_msg, sensor_msgs::image_encodings::RGB8);

        // Read once per frame so brightness can be tuned while running.
        const double exposure =
            std::clamp(get_parameter("exposure").as_double(), 0.0, 4.0);
        // Brighten first so highlights clip to white, then get the water tint.
        rgb->image.convertTo(rgb->image, -1, exposure);
        cv::multiply(rgb->image, cv::Scalar(red_gain_, green_gain_, blue_gain_),
                     rgb->image);

        if (depth_msg)
        {
            // Read once per frame, not per pixel. This lets us switch haze
            // on/off live while keeping the camera pose and blur unchanged.
            const double beta = get_parameter("haze_beta").as_double();

            if (depth_msg->encoding != sensor_msgs::image_encodings::TYPE_32FC1 ||
                depth_msg->width != image_msg->width ||
                depth_msg->height != image_msg->height)
            {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 5000,
                    "Expected aligned 32FC1 depth matching RGB size; publishing tint only");
            }
            else
            {
                const auto depth = cv_bridge::toCvShare(depth_msg);

                if (max_blur_radius_ > 0)
                {
                    rgb->image = applyDepthBlur(
                        rgb->image, depth->image,
                        blur_near_m_, blur_far_m_, max_blur_radius_);
                }

                if (std::isfinite(beta) && beta > 0.0)
                {
                    const auto channel = [this](const char * name) {
                        return static_cast<float>(std::clamp<std::int64_t>(
                            get_parameter(name).as_int(), 0, 255));
                    };
                    const cv::Vec3f water(
                        channel("water_red"),
                        channel("water_green"),
                        channel("water_blue"));

                    applyDepthHaze(
                        rgb->image, depth->image, static_cast<float>(beta), water);
                }
            }
        }

        image_pub_->publish(*rgb->toImageMsg());
    }
    catch (const cv_bridge::Exception & error)
    {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 5000, "Image conversion failed: %s", error.what());
    }
    catch (const cv::Exception & error)
    {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 5000, "Image processing failed: %s", error.what());
    }
}

}  // namespace steelhead_gazebo

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<steelhead_gazebo::CameraPassthrough>(
        rclcpp::NodeOptions()));
    rclcpp::shutdown();
    return 0;
}
