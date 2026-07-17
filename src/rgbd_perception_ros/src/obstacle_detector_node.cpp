#include <algorithm>
#include <chrono>
#include <memory>
#include <string>

#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <rgbd_perception_msgs/msg/stage_metrics.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <rgbd_perception_msgs/msg/obstacle3_d_array.hpp>

#include "rgbd_perception_core/core.hpp"

class ObstacleDetectorNode : public rclcpp::Node
{
public:
  ObstacleDetectorNode() : Node("obstacle_detector_node")
  {
    rgbd_perception_core::PlaneConfig plane_config;
    plane_config.distance_threshold = declare_parameter("plane_distance_threshold", 0.025);
    plane_config.max_iterations = declare_parameter("plane_max_iterations", 100);
    plane_config.constrain_normal = declare_parameter("constrain_plane_normal", false);
    plane_config.axis = Eigen::Vector3f(
      static_cast<float>(declare_parameter("plane_axis_x", 0.0)),
      static_cast<float>(declare_parameter("plane_axis_y", 0.0)),
      static_cast<float>(declare_parameter("plane_axis_z", 1.0)));
    plane_config.eps_angle = declare_parameter("plane_eps_angle", 0.35);
    plane_segmenter_ = std::make_unique<rgbd_perception_core::PlaneSegmenter>(plane_config);

    rgbd_perception_core::ClusterConfig cluster_config;
    cluster_config.tolerance = declare_parameter("cluster_tolerance", 0.06);
    cluster_config.min_size = declare_parameter("min_cluster_size", 20);
    cluster_config.max_size = declare_parameter("max_cluster_size", 100000);
    clusterer_ = std::make_unique<rgbd_perception_core::EuclideanObstacleClusterer>(
      cluster_config);
    remove_plane_ = declare_parameter("remove_plane", true);

    non_plane_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/points_non_plane", rclcpp::SensorDataQoS());
    obstacle_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/obstacle_clouds", rclcpp::SensorDataQoS());
    obstacle_pub_ = create_publisher<rgbd_perception_msgs::msg::Obstacle3DArray>(
      "/obstacles", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/obstacle_markers", 10);
    metrics_pub_ = create_publisher<rgbd_perception_msgs::msg::StageMetrics>(
      "/metrics/stages", 50);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/points_filtered", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {process(message);});
  }

private:
  static visualization_msgs::msg::Marker boxMarker(
    const std_msgs::msg::Header & header, const rgbd_perception_core::Obstacle & obstacle)
  {
    visualization_msgs::msg::Marker marker;
    marker.header = header;
    marker.ns = "boxes";
    marker.id = obstacle.id;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = obstacle.box.centroid.x();
    marker.pose.position.y = obstacle.box.centroid.y();
    marker.pose.position.z = obstacle.box.centroid.z();
    marker.pose.orientation.w = 1.0;
    marker.scale.x = std::max(0.005F, obstacle.box.size.x());
    marker.scale.y = std::max(0.005F, obstacle.box.size.y());
    marker.scale.z = std::max(0.005F, obstacle.box.size.z());
    marker.color.r = 0.1F;
    marker.color.g = 0.9F;
    marker.color.b = 0.2F;
    marker.color.a = 0.25F;
    return marker;
  }

  static visualization_msgs::msg::Marker centroidMarker(
    const std_msgs::msg::Header & header, const rgbd_perception_core::Obstacle & obstacle)
  {
    auto marker = boxMarker(header, obstacle);
    marker.ns = "centroids";
    marker.id = obstacle.id;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.scale.x = marker.scale.y = marker.scale.z = 0.04;
    marker.color.r = 1.0F;
    marker.color.g = 0.3F;
    marker.color.b = 0.1F;
    marker.color.a = 1.0F;
    return marker;
  }

  static visualization_msgs::msg::Marker idMarker(
    const std_msgs::msg::Header & header, const rgbd_perception_core::Obstacle & obstacle)
  {
    auto marker = centroidMarker(header, obstacle);
    marker.ns = "ids";
    marker.id = obstacle.id;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.pose.position.z += obstacle.box.size.z() * 0.5F + 0.08F;
    marker.scale.z = 0.10;
    marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0F;
    marker.text = "ID " + std::to_string(obstacle.id);
    return marker;
  }

  void process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & message)
  {
    try {
      using rgbd_perception_core::Cloud;
      auto input = Cloud::Ptr(new Cloud);
      pcl::fromROSMsg(*message, *input);

      const auto segmentation_start = std::chrono::steady_clock::now();
      const auto plane_result = plane_segmenter_->segment(input);
      const double segmentation_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - segmentation_start).count();
      const auto non_plane = remove_plane_ && plane_result.found ? plane_result.non_plane : input;

      sensor_msgs::msg::PointCloud2 non_plane_message;
      pcl::toROSMsg(*non_plane, non_plane_message);
      non_plane_message.header = message->header;
      non_plane_pub_->publish(non_plane_message);

      const auto clustering_start = std::chrono::steady_clock::now();
      const auto obstacles = clusterer_->cluster(non_plane);
      const double clustering_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - clustering_start).count();

      Cloud merged_cloud;
      rgbd_perception_msgs::msg::Obstacle3DArray obstacle_array;
      obstacle_array.header = message->header;
      visualization_msgs::msg::MarkerArray marker_array;
      visualization_msgs::msg::Marker delete_all;
      delete_all.header = message->header;
      delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
      marker_array.markers.push_back(delete_all);

      for (const auto & obstacle : obstacles) {
        merged_cloud += *obstacle.cloud;
        rgbd_perception_msgs::msg::Obstacle3D output;
        output.id = obstacle.id;
        output.centroid.x = obstacle.box.centroid.x();
        output.centroid.y = obstacle.box.centroid.y();
        output.centroid.z = obstacle.box.centroid.z();
        output.size.x = obstacle.box.size.x();
        output.size.y = obstacle.box.size.y();
        output.size.z = obstacle.box.size.z();
        output.confidence = 1.0F;
        obstacle_array.obstacles.push_back(output);
        marker_array.markers.push_back(boxMarker(message->header, obstacle));
        marker_array.markers.push_back(centroidMarker(message->header, obstacle));
        marker_array.markers.push_back(idMarker(message->header, obstacle));
      }

      sensor_msgs::msg::PointCloud2 merged_message;
      pcl::toROSMsg(merged_cloud, merged_message);
      merged_message.header = message->header;
      obstacle_cloud_pub_->publish(merged_message);
      obstacle_pub_->publish(obstacle_array);
      marker_pub_->publish(marker_array);

      rgbd_perception_msgs::msg::StageMetrics segmentation_metrics;
      segmentation_metrics.header = message->header;
      segmentation_metrics.stage = "segmentation";
      segmentation_metrics.latency_ms = segmentation_ms;
      segmentation_metrics.input_points = input->size();
      segmentation_metrics.output_points = non_plane->size();
      metrics_pub_->publish(segmentation_metrics);
      rgbd_perception_msgs::msg::StageMetrics clustering_metrics;
      clustering_metrics.header = message->header;
      clustering_metrics.stage = "clustering";
      clustering_metrics.latency_ms = clustering_ms;
      clustering_metrics.input_points = non_plane->size();
      clustering_metrics.output_points = obstacles.size();
      metrics_pub_->publish(clustering_metrics);
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Detection rejected cloud: %s", error.what());
    }
  }

  bool remove_plane_{true};
  std::unique_ptr<rgbd_perception_core::PlaneSegmenter> plane_segmenter_;
  std::unique_ptr<rgbd_perception_core::EuclideanObstacleClusterer> clusterer_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr non_plane_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_cloud_pub_;
  rclcpp::Publisher<rgbd_perception_msgs::msg::Obstacle3DArray>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<rgbd_perception_msgs::msg::StageMetrics>::SharedPtr metrics_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ObstacleDetectorNode>());
  } catch (const std::exception & error) {
    fprintf(stderr, "obstacle_detector_node: %s\n", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
