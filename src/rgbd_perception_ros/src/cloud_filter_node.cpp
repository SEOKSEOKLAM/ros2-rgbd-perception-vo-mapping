#include <memory>

#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <rgbd_perception_msgs/msg/stage_metrics.hpp>

#include "rgbd_perception_core/core.hpp"

class CloudFilterNode : public rclcpp::Node
{
public:
  CloudFilterNode() : Node("cloud_filter_node")
  {
    rgbd_perception_core::PreprocessConfig config;
    config.min_depth = declare_parameter("min_depth", 0.2);
    config.max_depth = declare_parameter("max_depth", 5.0);
    config.voxel_leaf_size = declare_parameter("voxel_leaf_size", 0.02);
    config.mean_k = declare_parameter("mean_k", 20);
    config.stddev_mul_threshold = declare_parameter("stddev_mul_threshold", 1.0);
    config.radius = declare_parameter("radius", 0.05);
    config.min_neighbors = declare_parameter("min_neighbors", 3);
    config.use_voxel_filter = declare_parameter("use_voxel_filter", true);
    config.use_outlier_filter = declare_parameter("use_outlier_filter", true);
    config.use_radius_filter = declare_parameter("use_radius_filter", false);
    preprocessor_ = std::make_unique<rgbd_perception_core::CloudPreprocessor>(config);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/points_filtered", rclcpp::SensorDataQoS());
    metrics_pub_ = create_publisher<rgbd_perception_msgs::msg::StageMetrics>(
      "/metrics/stages", 50);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/points_raw", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {process(message);});
  }

private:
  void process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & message)
  {
    try {
      auto input = rgbd_perception_core::Cloud::Ptr(new rgbd_perception_core::Cloud);
      pcl::fromROSMsg(*message, *input);
      rgbd_perception_core::StageTiming timing;
      const auto output_cloud = preprocessor_->process(input, &timing);
      sensor_msgs::msg::PointCloud2 output;
      pcl::toROSMsg(*output_cloud, output);
      output.header = message->header;
      cloud_pub_->publish(output);
      rgbd_perception_msgs::msg::StageMetrics metrics;
      metrics.header = message->header;
      metrics.stage = "filtering";
      metrics.latency_ms = timing.crop_ms + timing.voxel_ms + timing.outlier_ms;
      metrics.input_points = timing.input_points;
      metrics.output_points = timing.output_points;
      metrics_pub_->publish(metrics);
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Filtering rejected cloud: %s", error.what());
    }
  }

  std::unique_ptr<rgbd_perception_core::CloudPreprocessor> preprocessor_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<rgbd_perception_msgs::msg::StageMetrics>::SharedPtr metrics_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CloudFilterNode>());
  } catch (const std::exception & error) {
    fprintf(stderr, "cloud_filter_node: %s\n", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
