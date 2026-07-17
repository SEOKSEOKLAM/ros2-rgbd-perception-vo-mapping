#include "rgbd_mapping_core/mapping.hpp"

#include <atomic>
#include <filesystem>
#include <memory>
#include <mutex>

#include <cv_bridge/cv_bridge.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace {
Eigen::Isometry3d poseOf(const geometry_msgs::msg::Pose& p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (q.norm() < 1e-9) throw std::runtime_error("invalid odometry quaternion");
  T.linear() = q.normalized().toRotationMatrix();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z); return T;
}
}

class VoGuidedMappingNode final : public rclcpp::Node {
 public:
  using Sync = message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image,
      sensor_msgs::msg::CameraInfo, nav_msgs::msg::Odometry>;
  VoGuidedMappingNode() : Node("vo_guided_mapping_node"),
      map_(declare_parameter("map_voxel_size_m", 0.04), static_cast<std::size_t>(declare_parameter("maximum_voxels", 2000000))) {
    config_.min_depth_m = declare_parameter("min_depth_m", 0.2); config_.max_depth_m = declare_parameter("max_depth_m", 2.0);
    config_.depth_scale = declare_parameter("depth_scale", 0.0002); config_.pixel_stride = declare_parameter("pixel_stride", 2);
    config_.frame_voxel_size_m = declare_parameter("frame_voxel_size_m", 0.02); config_.map_voxel_size_m = get_parameter("map_voxel_size_m").as_double();
    config_.maximum_voxels = static_cast<std::size_t>(get_parameter("maximum_voxels").as_int());
    config_.minimum_observations_per_voxel = static_cast<std::uint64_t>(declare_parameter("minimum_observations_per_voxel", 1));
    config_.keyframe_min_translation_m = declare_parameter("min_translation_m", 0.10);
    config_.keyframe_min_rotation_deg = declare_parameter("min_rotation_deg", 8.0);
    config_.keyframe_min_frame_gap = declare_parameter("min_frame_gap", 3); config_.keyframe_max_frame_gap = declare_parameter("max_frame_gap", 15);
    global_enabled_ = declare_parameter("publish_global_cloud", true); save_on_shutdown_ = declare_parameter("save_on_shutdown", false);
    save_directory_ = declare_parameter("save_directory", std::string("mapping_output"));
    selector_ = std::make_unique<rgbd_mapping_core::MappingKeyframeSelector>(config_);
    global_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/mapping/global_cloud", 1);
    current_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/mapping/current_keyframe", rclcpp::SensorDataQoS());
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/mapping/keyframe_path", 1);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/mapping/diagnostics", 5);
    service_ = create_service<std_srvs::srv::Trigger>("/mapping/save_map",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = saveMaps(response->message);
      });
    color_.subscribe(this, "/camera/color/image_raw", rmw_qos_profile_sensor_data); depth_.subscribe(this, "/camera/depth/image_raw", rmw_qos_profile_sensor_data);
    info_.subscribe(this, "/camera/camera_info", rmw_qos_profile_sensor_data); odom_.subscribe(this, "/vo/odometry", rmw_qos_profile_sensor_data);
    synchronizer_ = std::make_shared<message_filters::Synchronizer<Sync>>(Sync(20), color_, depth_, info_, odom_);
    synchronizer_->registerCallback(&VoGuidedMappingNode::onFrame, this);
    const double rate = declare_parameter("global_cloud_publish_rate_hz", 0.5);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / std::max(0.01, rate))), [this] { publishGlobal(); });
    path_.header.frame_id = "vo_world";
  }
  ~VoGuidedMappingNode() override { if (save_on_shutdown_) { std::string reason; saveMaps(reason); } }

 private:
  void onFrame(const sensor_msgs::msg::Image::ConstSharedPtr& color, const sensor_msgs::msg::Image::ConstSharedPtr& depth,
               const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info, const nav_msgs::msg::Odometry::ConstSharedPtr& odom) {
    try {
      rgbd_mapping_core::MappingPose pose; pose.frame_index = frame_index_++; pose.timestamp = rclcpp::Time(color->header.stamp).seconds();
      pose.T_world_camera = poseOf(odom->pose.pose); pose.state = rgbd_vo_core::TrackingState::TRACKING;
      pose.vo_inlier_ratio = 1.0; pose.vo_reprojection_rmse_px = 0.0;
      const auto decision = selector_->evaluate(pose); if (!decision.accepted) return;
      rgbd_mapping_core::CameraModel camera{info->k[0], info->k[4], info->k[2], info->k[5], static_cast<int>(info->width), static_cast<int>(info->height)};
      rgbd_mapping_core::RgbdCloudBuilder builder(camera, config_);
      auto local = builder.build(cv_bridge::toCvShare(color, "bgr8")->image, cv_bridge::toCvShare(depth)->image).cloud;
      auto world = rgbd_mapping_core::MapFusionPipeline::transformCloud(local, pose.T_world_camera);
      { std::scoped_lock lock(mutex_); const auto integrated = map_.integrate(world, keyframes_); if (!integrated.success) throw std::runtime_error(integrated.failure_reason); ++keyframes_; }
      publishCloud(local, color->header.stamp, "vo_world", current_pub_, pose.T_world_camera);
      geometry_msgs::msg::PoseStamped stamped; stamped.header.stamp = color->header.stamp; stamped.header.frame_id = "vo_world"; stamped.pose = odom->pose.pose;
      path_.header.stamp = color->header.stamp; path_.poses.push_back(stamped); path_pub_->publish(path_); publishDiagnostic("keyframe_integrated", 0);
    } catch (const std::exception& e) { publishDiagnostic(e.what(), 2); }
  }
  void publishCloud(const rgbd_mapping_core::Cloud::ConstPtr& cloud, const builtin_interfaces::msg::Time& stamp, const std::string& frame,
                    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher, const Eigen::Isometry3d& transform = Eigen::Isometry3d::Identity()) {
    auto output = transform.isApprox(Eigen::Isometry3d::Identity()) ? rgbd_mapping_core::Cloud::Ptr(new rgbd_mapping_core::Cloud(*cloud)) : rgbd_mapping_core::MapFusionPipeline::transformCloud(cloud, transform);
    sensor_msgs::msg::PointCloud2 message; pcl::toROSMsg(*output, message); message.header.frame_id = frame; message.header.stamp = stamp; publisher->publish(message);
  }
  void publishGlobal() { if (!global_enabled_) return; rgbd_mapping_core::Cloud::Ptr cloud; { std::scoped_lock lock(mutex_); cloud = map_.toCloud(config_.minimum_observations_per_voxel); } builtin_interfaces::msg::Time stamp = now(); publishCloud(cloud, stamp, "vo_world", global_pub_); }
  bool saveMaps(std::string& reason) {
    try { rgbd_mapping_core::Cloud::Ptr cloud; { std::scoped_lock lock(mutex_); cloud = map_.toCloud(config_.minimum_observations_per_voxel); }
      std::filesystem::create_directories(save_directory_); const auto pcd = std::filesystem::path(save_directory_) / "vo_guided_map.pcd"; const auto ply = std::filesystem::path(save_directory_) / "vo_guided_map.ply";
      const auto pcd_tmp = pcd.string() + ".tmp"; const auto ply_tmp = ply.string() + ".tmp"; if (!rgbd_mapping_core::MapSerializer::savePcdAscii(pcd_tmp, cloud, &reason) || !rgbd_mapping_core::MapSerializer::savePlyAscii(ply_tmp, cloud, &reason)) return false;
      std::filesystem::rename(pcd_tmp, pcd); std::filesystem::rename(ply_tmp, ply); reason = "saved atomically: " + pcd.string(); return true;
    } catch (const std::exception& e) { reason = e.what(); return false; }
  }
  void publishDiagnostic(const std::string& text, std::uint8_t level) { diagnostic_msgs::msg::DiagnosticArray a; a.header.stamp = now(); diagnostic_msgs::msg::DiagnosticStatus s; s.name="vo_guided_mapping"; s.level=level; s.message=text; diagnostic_msgs::msg::KeyValue v; v.key="keyframes"; v.value=std::to_string(keyframes_); s.values.push_back(v); a.status.push_back(s); diag_pub_->publish(a); }
  rgbd_mapping_core::MappingConfig config_; rgbd_mapping_core::IncrementalVoxelMap map_; std::unique_ptr<rgbd_mapping_core::MappingKeyframeSelector> selector_; std::mutex mutex_;
  std::size_t frame_index_{0}, keyframes_{0}; bool global_enabled_{true}, save_on_shutdown_{false}; std::string save_directory_; nav_msgs::msg::Path path_;
  message_filters::Subscriber<sensor_msgs::msg::Image> color_, depth_; message_filters::Subscriber<sensor_msgs::msg::CameraInfo> info_; message_filters::Subscriber<nav_msgs::msg::Odometry> odom_; std::shared_ptr<message_filters::Synchronizer<Sync>> synchronizer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_pub_, current_pub_; rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_; rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_; rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_; rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char** argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<VoGuidedMappingNode>()); rclcpp::shutdown(); }
