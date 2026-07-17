#include <chrono>
#include <memory>

#include <cv_bridge/cv_bridge.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <rgbd_perception_msgs/msg/stage_metrics.hpp>

#include "rgbd_perception_core/core.hpp"

class RgbdToCloudNode : public rclcpp::Node
{
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::Image, sensor_msgs::msg::Image, sensor_msgs::msg::CameraInfo>;

public:
  RgbdToCloudNode()
  : Node("rgbd_to_cloud_node"),
    rgb_sub_(this, "/camera/color/image_raw", rmw_qos_profile_sensor_data),
    depth_sub_(this, "/camera/depth/image_raw", rmw_qos_profile_sensor_data),
    info_sub_(this, "/camera/camera_info", rmw_qos_profile_sensor_data)
  {
    rgbd_perception_core::ProjectionConfig config;
    config.depth_scale = declare_parameter("depth_scale", 0.001);
    config.min_depth = declare_parameter("min_depth", 0.2);
    config.max_depth = declare_parameter("max_depth", 5.0);
    config.use_local_depth_filter = declare_parameter("use_local_depth_filter", false);
    config.local_depth_deviation_threshold = declare_parameter(
      "local_depth_deviation_threshold", 0.03);
    projector_ = std::make_unique<rgbd_perception_core::RgbdProjector>(config);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/points_raw", rclcpp::SensorDataQoS());
    metrics_pub_ = create_publisher<rgbd_perception_msgs::msg::StageMetrics>(
      "/metrics/stages", 50);
    synchronizer_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
      SyncPolicy(10), rgb_sub_, depth_sub_, info_sub_);
    synchronizer_->registerCallback(&RgbdToCloudNode::callback, this);
  }

private:
  void callback(
    const sensor_msgs::msg::Image::ConstSharedPtr & rgb_msg,
    const sensor_msgs::msg::Image::ConstSharedPtr & depth_msg,
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info_msg)
  {
    const auto start = std::chrono::steady_clock::now();
    try {
      if (rgb_msg->header.frame_id != depth_msg->header.frame_id ||
          rgb_msg->header.frame_id != info_msg->header.frame_id) {
        throw std::invalid_argument("RGB, depth, and CameraInfo frame_id must match");
      }
      const auto rgb = cv_bridge::toCvShare(rgb_msg, "bgr8");
      const auto depth = cv_bridge::toCvShare(depth_msg);
      const rgbd_perception_core::CameraModel camera{
        info_msg->k[0], info_msg->k[4], info_msg->k[2], info_msg->k[5],
        static_cast<int>(info_msg->width), static_cast<int>(info_msg->height)};
      const auto cloud = projector_->project(rgb->image, depth->image, camera);
      sensor_msgs::msg::PointCloud2 output;
      pcl::toROSMsg(*cloud, output);
      output.header = depth_msg->header;
      cloud_pub_->publish(output);
      rgbd_perception_msgs::msg::StageMetrics metrics;
      metrics.header = depth_msg->header;
      metrics.stage = "projection";
      metrics.latency_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
      metrics.input_points = depth_msg->width * depth_msg->height;
      metrics.output_points = cloud->size();
      metrics_pub_->publish(metrics);
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Projection rejected frame: %s", error.what());
    }
  }

  message_filters::Subscriber<sensor_msgs::msg::Image> rgb_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> depth_sub_;
  message_filters::Subscriber<sensor_msgs::msg::CameraInfo> info_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
  std::unique_ptr<rgbd_perception_core::RgbdProjector> projector_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<rgbd_perception_msgs::msg::StageMetrics>::SharedPtr metrics_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<RgbdToCloudNode>());
  } catch (const std::exception & error) {
    fprintf(stderr, "rgbd_to_cloud_node: %s\n", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
