#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

class ImageDecimator : public rclcpp::Node
{
public:
  ImageDecimator()
  : Node("image_decimator")
  {
    decimation_x_ = declare_parameter<int>("decimation_x", 2);
    decimation_y_ = declare_parameter<int>("decimation_y", 2);
    offset_x_ = declare_parameter<int>("offset_x", 0);
    offset_y_ = declare_parameter<int>("offset_y", 0);
    width_ = declare_parameter<int>("width", 0);
    height_ = declare_parameter<int>("height", 0);
    interpolation_ = declare_parameter<std::string>("interpolation", "area");

    image_pub_ = create_publisher<sensor_msgs::msg::Image>("decimated/image_raw", rclcpp::QoS(10));
    camera_info_pub_ =
      create_publisher<sensor_msgs::msg::CameraInfo>("decimated/camera_info", rclcpp::QoS(10));

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera_info", rclcpp::QoS(10),
      std::bind(&ImageDecimator::on_camera_info, this, std::placeholders::_1));

    // The full image is received only while someone uses the small one.
    subscription_timer_ =
      create_wall_timer(std::chrono::milliseconds(500), [this]() {update_subscription();});
    update_subscription();
  }

private:
  void update_subscription()
  {
    const bool image_needed =
      image_pub_->get_subscription_count() > 0 || camera_info_pub_->get_subscription_count() > 0;
    if (image_needed && !image_sub_) {
      image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "image_raw", rclcpp::QoS(10),
        std::bind(&ImageDecimator::on_image, this, std::placeholders::_1));
    } else if (!image_needed) {
      image_sub_.reset();
    }
  }

  void on_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    camera_info_ = msg;
  }

  void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    try {
      const cv_bridge::CvImageConstPtr cv_image = cv_bridge::toCvShare(msg, msg->encoding);
      const cv::Mat cropped = crop(cv_image->image);
      const cv::Size size = output_size(cropped);

      // OpenCV writes the result directly in the message.
      auto output = std::make_unique<sensor_msgs::msg::Image>();
      output->header = msg->header;
      output->encoding = msg->encoding;
      output->is_bigendian = msg->is_bigendian;
      output->width = size.width;
      output->height = size.height;
      output->step = size.width * cropped.elemSize();
      output->data.resize(output->step * output->height);
      cv::Mat output_image(size, cropped.type(), output->data.data(), output->step);
      cv::resize(
        cropped, output_image, size, 0.0, 0.0,
        interpolation_ == "nearest" ? cv::INTER_NEAREST : cv::INTER_AREA);
      image_pub_->publish(std::move(output));

      if (camera_info_) {
        camera_info_pub_->publish(
          decimated_camera_info(msg->header, cropped.cols, cropped.rows, size.width, size.height));
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_logger(), "Failed to decimate image: %s", ex.what());
    }
  }

  cv::Mat crop(const cv::Mat & image) const
  {
    const int x0 = std::clamp(offset_x_, 0, image.cols);
    const int y0 = std::clamp(offset_y_, 0, image.rows);
    return image(cv::Rect(x0, y0, image.cols - x0, image.rows - y0));
  }

  cv::Size output_size(const cv::Mat & image) const
  {
    const int safe_decimation_x = std::max(decimation_x_, 1);
    const int safe_decimation_y = std::max(decimation_y_, 1);
    const int output_width = width_ > 0 ? width_ : std::max(image.cols / safe_decimation_x, 1);
    const int output_height = height_ > 0 ? height_ : std::max(image.rows / safe_decimation_y, 1);
    return cv::Size(output_width, output_height);
  }

  sensor_msgs::msg::CameraInfo decimated_camera_info(
    const std_msgs::msg::Header & header,
    int source_width,
    int source_height,
    int width,
    int height) const
  {
    sensor_msgs::msg::CameraInfo info = *camera_info_;
    info.header = header;
    info.width = width;
    info.height = height;

    const double dx = static_cast<double>(source_width) / static_cast<double>(width);
    const double dy = static_cast<double>(source_height) / static_cast<double>(height);
    const double ox = static_cast<double>(offset_x_);
    const double oy = static_cast<double>(offset_y_);

    info.k[0] /= dx;
    info.k[2] = (info.k[2] - ox) / dx;
    info.k[4] /= dy;
    info.k[5] = (info.k[5] - oy) / dy;

    info.p[0] /= dx;
    info.p[2] = (info.p[2] - ox) / dx;
    info.p[5] /= dy;
    info.p[6] = (info.p[6] - oy) / dy;

    info.binning_x = std::max(info.binning_x, 1u) * static_cast<uint32_t>(std::max(decimation_x_, 1));
    info.binning_y = std::max(info.binning_y, 1u) * static_cast<uint32_t>(std::max(decimation_y_, 1));
    info.roi.x_offset = 0;
    info.roi.y_offset = 0;
    info.roi.width = width;
    info.roi.height = height;
    return info;
  }

  int decimation_x_;
  int decimation_y_;
  int offset_x_;
  int offset_y_;
  int width_;
  int height_;
  std::string interpolation_;

  sensor_msgs::msg::CameraInfo::SharedPtr camera_info_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::TimerBase::SharedPtr subscription_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImageDecimator>());
  rclcpp::shutdown();
  return 0;
}
