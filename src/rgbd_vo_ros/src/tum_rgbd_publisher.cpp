#include "rgbd_vo_core/vo.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace {

builtin_interfaces::msg::Time timestampMessage(double seconds) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<std::int32_t>(std::floor(seconds));
  stamp.nanosec = static_cast<std::uint32_t>(std::llround((seconds - stamp.sec) * 1e9));
  if (stamp.nanosec >= 1000000000U) { ++stamp.sec; stamp.nanosec -= 1000000000U; }
  return stamp;
}

class TumRgbdPublisher : public rclcpp::Node {
 public:
  TumRgbdPublisher() : Node("tum_rgbd_publisher") {
    const auto dataset = declare_parameter("dataset", "");
    if (dataset.empty()) throw std::runtime_error("dataset parameter is required");
    frame_id_ = declare_parameter("frame_id", "camera_link");
    const double publish_rate_hz = declare_parameter("publish_rate_hz", 15.0);
    const int max_frames = declare_parameter("max_frames", 0);
    shutdown_on_complete_ = declare_parameter("shutdown_on_complete", false);
    camera_ = {declare_parameter("camera.fx", 517.306408),
               declare_parameter("camera.fy", 516.469215),
               declare_parameter("camera.cx", 318.643040),
               declare_parameter("camera.cy", 255.313989),
               static_cast<int>(declare_parameter<std::int64_t>("camera.width", 640)),
               static_cast<int>(declare_parameter<std::int64_t>("camera.height", 480))};
    const double max_difference = declare_parameter("association_max_difference", 0.02);
    rgbd_vo_core::TumDatasetReader reader(dataset);
    std::string reason;
    if (!reader.validate(&reason)) throw std::runtime_error("dataset invalid: " + reason);
    frames_ = rgbd_vo_core::TimestampAssociator(max_difference).associate(
        reader.readList("rgb.txt"), reader.readList("depth.txt"));
    if (max_frames > 0 && frames_.size() > static_cast<std::size_t>(max_frames)) frames_.resize(max_frames);
    color_publisher_ = create_publisher<sensor_msgs::msg::Image>("/camera/color/image_raw", rclcpp::SensorDataQoS());
    depth_publisher_ = create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_raw", rclcpp::SensorDataQoS());
    info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info", rclcpp::SensorDataQoS());
    const auto period = std::chrono::duration<double>(1.0 / std::max(0.1, publish_rate_hz));
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                               std::bind(&TumRgbdPublisher::publishNext, this));
    RCLCPP_INFO(get_logger(), "Publishing %zu associated TUM RGB-D frames (ground truth is not read)", frames_.size());
  }

 private:
  void publishNext() {
    if (index_ >= frames_.size()) {
      RCLCPP_INFO(get_logger(), "Completed bounded TUM publication: %zu frames", index_);
      timer_->cancel();
      if (shutdown_on_complete_) rclcpp::shutdown();
      return;
    }
    const auto& frame = frames_[index_++];
    const cv::Mat color = cv::imread(frame.rgb.path.string(), cv::IMREAD_COLOR);
    const cv::Mat depth = cv::imread(frame.depth.path.string(), cv::IMREAD_UNCHANGED);
    if (color.empty() || depth.empty()) {
      RCLCPP_ERROR(get_logger(), "Failed to read frame %zu", index_ - 1);
      return;
    }
    std_msgs::msg::Header color_header;
    color_header.stamp = timestampMessage(frame.rgb.timestamp);
    color_header.frame_id = frame_id_;
    std_msgs::msg::Header depth_header = color_header;
    depth_header.stamp = timestampMessage(frame.depth.timestamp);
    color_publisher_->publish(*cv_bridge::CvImage(color_header, sensor_msgs::image_encodings::BGR8, color).toImageMsg());
    depth_publisher_->publish(*cv_bridge::CvImage(depth_header, sensor_msgs::image_encodings::TYPE_16UC1, depth).toImageMsg());
    sensor_msgs::msg::CameraInfo info;
    info.header = color_header;
    info.width = camera_.width;
    info.height = camera_.height;
    info.k = {camera_.fx, 0.0, camera_.cx, 0.0, camera_.fy, camera_.cy, 0.0, 0.0, 1.0};
    info.p = {camera_.fx, 0.0, camera_.cx, 0.0, 0.0, camera_.fy, camera_.cy, 0.0, 0.0, 0.0, 1.0, 0.0};
    info.distortion_model = "plumb_bob";
    info_publisher_->publish(info);
  }

  std::string frame_id_;
  bool shutdown_on_complete_{false};
  rgbd_vo_core::CameraModel camera_;
  std::vector<rgbd_vo_core::AssociatedFrame> frames_;
  std::size_t index_{0};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr color_publisher_, depth_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<TumRgbdPublisher>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("tum_rgbd_publisher"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
