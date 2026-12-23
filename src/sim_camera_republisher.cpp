#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <camera_info_manager/camera_info_manager.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

class SimCameraRepublisher : public rclcpp::Node
{
public:
  SimCameraRepublisher()
  : Node("sim_camera_republisher"),
    camera_info_manager_(this)
  {
    const std::string input_image_topic =
      declare_parameter<std::string>("input_image_topic", "");
    const std::string input_compressed_topic =
      declare_parameter<std::string>("input_compressed_topic", "");
    const std::string camera_name = declare_parameter<std::string>("camera_name", "");
    const std::string camera_info_url =
      declare_parameter<std::string>("camera_info_url", "");
    frame_id_ = declare_parameter<std::string>("frame_id", "");

    if (input_image_topic.empty()) {
      throw std::runtime_error("Parameter 'input_image_topic' cannot be empty.");
    }

    if (!camera_name.empty()) {
      camera_info_manager_.setCameraName(camera_name);
    }
    if (!camera_info_url.empty() && !camera_info_manager_.loadCameraInfo(camera_info_url)) {
      RCLCPP_WARN(
        get_logger(),
        "Failed to load camera calibration from '%s'. Publishing basic CameraInfo.",
        camera_info_url.c_str());
    }

    const auto sensor_qos = rclcpp::SensorDataQoS();
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("image_raw", sensor_qos);
    camera_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", rclcpp::QoS(10));

    input_image_topic_ = input_image_topic;
    input_compressed_topic_ =
      input_compressed_topic.empty() ? input_image_topic + "/compressed" : input_compressed_topic;
    compressed_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      "image_raw/compressed", sensor_qos);

    // The images are received only while someone uses them.
    subscription_timer_ =
      create_wall_timer(std::chrono::milliseconds(500), [this]() {update_subscriptions();});
    update_subscriptions();

    RCLCPP_INFO(
      get_logger(),
      "Republishing simulated camera image '%s' as 'image_raw'",
      input_image_topic.c_str());
  }

private:
  void update_subscriptions()
  {
    const bool image_needed =
      image_pub_->get_subscription_count() > 0 || camera_info_pub_->get_subscription_count() > 0;
    if (image_needed && !image_sub_) {
      image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        input_image_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::UniquePtr image) {on_image(std::move(image));});
    } else if (!image_needed) {
      image_sub_.reset();
    }

    const bool compressed_needed = compressed_pub_->get_subscription_count() > 0;
    if (compressed_needed && !compressed_sub_) {
      compressed_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
        input_compressed_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CompressedImage::UniquePtr image) {
          on_compressed_image(std::move(image));
        });
    } else if (!compressed_needed) {
      compressed_sub_.reset();
    }
  }

  void on_image(sensor_msgs::msg::Image::UniquePtr image)
  {
    if (!frame_id_.empty()) {
      image->header.frame_id = frame_id_;
    }

    sensor_msgs::msg::CameraInfo info = camera_info_manager_.getCameraInfo();
    info.header = image->header;
    if (info.width == 0) {
      info.width = image->width;
    }
    if (info.height == 0) {
      info.height = image->height;
    }

    image_pub_->publish(std::move(image));
    camera_info_pub_->publish(info);
  }

  void on_compressed_image(sensor_msgs::msg::CompressedImage::UniquePtr image)
  {
    if (!frame_id_.empty()) {
      image->header.frame_id = frame_id_;
    }
    compressed_pub_->publish(std::move(image));
  }

  std::string input_image_topic_;
  std::string input_compressed_topic_;
  std::string frame_id_;
  camera_info_manager::CameraInfoManager camera_info_manager_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_sub_;
  rclcpp::TimerBase::SharedPtr subscription_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimCameraRepublisher>());
  rclcpp::shutdown();
  return 0;
}
