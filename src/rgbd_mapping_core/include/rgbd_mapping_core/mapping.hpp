#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "rgbd_perception_core/core.hpp"
#include "rgbd_vo_core/vo.hpp"

namespace rgbd_mapping_core {

using PointT = pcl::PointXYZRGB;
using Cloud = pcl::PointCloud<PointT>;
using CameraModel = rgbd_perception_core::CameraModel;

struct MappingConfig {
  double min_depth_m{0.2};
  double max_depth_m{5.0};
  double depth_scale{0.0002};
  int pixel_stride{2};
  double frame_voxel_size_m{0.02};
  double map_voxel_size_m{0.04};
  bool enable_frame_voxel_filter{true};
  bool enable_map_voxel_fusion{true};
  std::string color_fusion_mode{"mean"};
  std::uint64_t minimum_observations_per_voxel{1};
  std::size_t maximum_voxels{2000000};
  double keyframe_min_translation_m{0.10};
  double keyframe_min_rotation_deg{8.0};
  int keyframe_min_frame_gap{3};
  int keyframe_max_frame_gap{15};
  double minimum_vo_inlier_ratio{0.25};
  double maximum_vo_reprojection_rmse_px{3.0};
  bool accept_degraded_frames{false};
  double association_max_difference_s{0.02};
  double evaluation_voxel_size_m{0.05};
  bool valid(std::string* reason = nullptr) const;
};

struct MappingPose {
  std::size_t frame_index{0};
  double timestamp{0.0};
  Eigen::Isometry3d T_world_camera{Eigen::Isometry3d::Identity()};
  rgbd_vo_core::TrackingState state{rgbd_vo_core::TrackingState::TRACKING};
  double vo_inlier_ratio{1.0};
  double vo_reprojection_rmse_px{0.0};
};

struct MappingFrame {
  std::size_t frame_index{0};
  double timestamp{0.0};
  std::filesystem::path rgb_path;
  std::filesystem::path depth_path;
  Eigen::Isometry3d T_world_camera{Eigen::Isometry3d::Identity()};
  rgbd_vo_core::TrackingState state{rgbd_vo_core::TrackingState::TRACKING};
  double vo_inlier_ratio{1.0};
  double vo_reprojection_rmse_px{0.0};
};

class MappingDatasetReader {
 public:
  explicit MappingDatasetReader(std::filesystem::path dataset_root);
  std::vector<rgbd_vo_core::AssociatedFrame> associatedRgbd(double max_difference_s) const;
  static std::vector<MappingPose> readTumTrajectory(const std::filesystem::path& path);
  static std::vector<MappingPose> readVoTrajectoryWithMetrics(
      const std::filesystem::path& trajectory_path,
      const std::filesystem::path& metrics_path);
  static std::vector<MappingFrame> joinFramesAndPoses(
      const std::vector<rgbd_vo_core::AssociatedFrame>& frames,
      const std::vector<MappingPose>& poses, double max_difference_s);
 private:
  std::filesystem::path root_;
};

struct CloudBuildResult {
  Cloud::Ptr cloud{new Cloud};
  std::size_t source_point_count{0};
  std::size_t valid_point_count{0};
  std::size_t filtered_point_count{0};
  double generation_ms{0.0};
  double filter_ms{0.0};
};

class RgbdCloudBuilder {
 public:
  RgbdCloudBuilder(CameraModel camera, MappingConfig config);
  CloudBuildResult build(const cv::Mat& color, const cv::Mat& depth) const;
  std::optional<PointT> backProject(const cv::Mat& color, const cv::Mat& depth,
                                    int u, int v) const;
 private:
  CameraModel camera_;
  MappingConfig config_;
};

struct KeyframeDecision {
  bool accepted{false};
  std::string reason;
  double translation_m{0.0};
  double rotation_deg{0.0};
  int frame_gap{0};
};

class MappingKeyframeSelector {
 public:
  explicit MappingKeyframeSelector(MappingConfig config);
  KeyframeDecision evaluate(const MappingPose& pose);
  void reset();
 private:
  MappingConfig config_;
  std::optional<MappingPose> last_keyframe_;
};

struct VoxelKey {
  std::int64_t ix{0}, iy{0}, iz{0};
  bool operator==(const VoxelKey& other) const;
  bool operator<(const VoxelKey& other) const;
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& key) const noexcept;
};

struct VoxelAccumulator {
  double sum_x{0.0}, sum_y{0.0}, sum_z{0.0};
  std::uint64_t sum_r{0}, sum_g{0}, sum_b{0};
  std::uint64_t observation_count{0};
  std::size_t last_keyframe_id{0};
  void add(const PointT& point, std::size_t keyframe_id);
  PointT meanPoint() const;
};

struct IntegrationResult {
  bool success{true};
  std::size_t input_points{0};
  std::size_t new_voxels{0};
  std::size_t updated_voxels{0};
  std::size_t total_voxels{0};
  std::string failure_reason;
};

class IncrementalVoxelMap {
 public:
  explicit IncrementalVoxelMap(double voxel_size_m = 0.04,
                               std::size_t maximum_voxels = 2000000);
  std::optional<VoxelKey> keyForPoint(const PointT& point) const;
  IntegrationResult integrate(const Cloud::ConstPtr& cloud, std::size_t keyframe_id);
  Cloud::Ptr toCloud(std::uint64_t minimum_observations = 1) const;
  std::vector<std::pair<VoxelKey, VoxelAccumulator>> sortedVoxels() const;
  std::size_t size() const { return voxels_.size(); }
  double voxelSize() const { return voxel_size_m_; }
 private:
  double voxel_size_m_;
  std::size_t maximum_voxels_;
  std::unordered_map<VoxelKey, VoxelAccumulator, VoxelKeyHash> voxels_;
};

struct MappingFrameMetrics {
  std::size_t frame_index{0};
  double timestamp{0.0};
  bool keyframe{false};
  std::string decision_reason;
  double translation_from_previous_keyframe_m{0.0};
  double rotation_from_previous_keyframe_deg{0.0};
  std::size_t source_point_count{0};
  std::size_t valid_point_count{0};
  std::size_t frame_filtered_point_count{0};
  std::size_t transformed_point_count{0};
  std::size_t new_voxels{0};
  std::size_t updated_voxels{0};
  std::size_t total_map_voxels{0};
  double cloud_generation_ms{0.0};
  double frame_filter_ms{0.0};
  double transform_ms{0.0};
  double voxel_integration_ms{0.0};
  double total_mapping_ms{0.0};
  std::size_t process_rss_kb{0};
};

struct MapBuildResult {
  bool success{false};
  Cloud::Ptr map{new Cloud};
  std::vector<MappingPose> keyframes;
  std::vector<MappingFrameMetrics> frame_metrics;
  std::size_t raw_fused_point_count{0};
  std::size_t peak_voxel_count{0};
  std::size_t peak_rss_kb{0};
  double build_time_s{0.0};
  std::string failure_reason;
};

class MapFusionPipeline {
 public:
  MapFusionPipeline(CameraModel camera, MappingConfig config);
  MapBuildResult build(const std::vector<MappingFrame>& frames,
                       const std::optional<std::vector<std::size_t>>& fixed_keyframe_indices = std::nullopt);
  static Cloud::Ptr transformCloud(const Cloud::ConstPtr& cloud,
                                   const Eigen::Isometry3d& T_world_camera);
 private:
  CameraModel camera_;
  MappingConfig config_;
};

class MapSerializer {
 public:
  static bool savePcdAscii(const std::filesystem::path& path, const Cloud::ConstPtr& cloud,
                           std::string* reason = nullptr);
  static bool savePlyAscii(const std::filesystem::path& path, const Cloud::ConstPtr& cloud,
                           std::string* reason = nullptr);
  static Cloud::Ptr loadPcd(const std::filesystem::path& path, std::string* reason = nullptr);
};

struct DistanceStatistics {
  double mean{std::numeric_limits<double>::quiet_NaN()};
  double median{std::numeric_limits<double>::quiet_NaN()};
  double rmse{std::numeric_limits<double>::quiet_NaN()};
  double p90{std::numeric_limits<double>::quiet_NaN()};
  double p95{std::numeric_limits<double>::quiet_NaN()};
  double max{std::numeric_limits<double>::quiet_NaN()};
};

struct FScoreResult {
  double threshold_m{0.0};
  double precision{0.0};
  double recall{0.0};
  double fscore{0.0};
};

struct MapBounds {
  Eigen::Vector3d minimum{Eigen::Vector3d::Zero()};
  Eigen::Vector3d maximum{Eigen::Vector3d::Zero()};
  double volume_m3{0.0};
};

struct MapEvaluationResult {
  bool success{false};
  std::size_t estimated_points{0};
  std::size_t reference_points{0};
  DistanceStatistics estimated_to_reference;
  DistanceStatistics reference_to_estimated;
  DistanceStatistics symmetric;
  double chamfer_style_mean_m{std::numeric_limits<double>::quiet_NaN()};
  std::vector<FScoreResult> fscores;
  MapBounds estimated_bounds;
  MapBounds reference_bounds;
  std::string failure_reason;
};

class MapConsistencyEvaluator {
 public:
  static MapEvaluationResult evaluate(const Cloud::ConstPtr& estimated,
                                      const Cloud::ConstPtr& reference,
                                      const std::vector<double>& thresholds = {0.03, 0.05, 0.10});
  static DistanceStatistics statistics(const std::vector<double>& distances);
  static MapBounds bounds(const Cloud::ConstPtr& cloud);
};

Eigen::Isometry3d trajectorySe3Alignment(const std::vector<MappingPose>& estimated,
                                         const std::vector<MappingPose>& groundtruth,
                                         double max_difference_s);
std::size_t processRssKb();
bool writeFrameMetricsCsv(const std::filesystem::path& path,
                          const std::vector<MappingFrameMetrics>& metrics);
bool writeKeyframesCsv(const std::filesystem::path& path,
                       const std::vector<MappingFrameMetrics>& metrics,
                       bool accepted);
bool writeKeyframeTrajectory(const std::filesystem::path& path,
                             const std::vector<MappingPose>& keyframes);

}  // namespace rgbd_mapping_core
