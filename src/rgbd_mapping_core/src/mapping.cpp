#include "rgbd_mapping_core/mapping.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include <Eigen/SVD>
#include <opencv2/imgcodecs.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace rgbd_mapping_core {
namespace {

double elapsedMs(std::chrono::steady_clock::time_point begin,
                 std::chrono::steady_clock::time_point end) {
  return std::chrono::duration<double, std::milli>(end - begin).count();
}

double percentile(std::vector<double> values, double fraction) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(values.begin(), values.end());
  const double position = fraction * static_cast<double>(values.size() - 1);
  const auto lower = static_cast<std::size_t>(std::floor(position));
  const auto upper = static_cast<std::size_t>(std::ceil(position));
  const double weight = position - static_cast<double>(lower);
  return values[lower] * (1.0 - weight) + values[upper] * weight;
}

Eigen::Isometry3d poseFromTum(double tx, double ty, double tz,
                             double qx, double qy, double qz, double qw) {
  Eigen::Quaterniond quaternion(qw, qx, qy, qz);
  if (quaternion.norm() <= 0.0 || !quaternion.coeffs().allFinite()) {
    throw std::runtime_error("invalid quaternion in trajectory");
  }
  quaternion.normalize();
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = quaternion.toRotationMatrix();
  pose.translation() = Eigen::Vector3d(tx, ty, tz);
  return pose;
}

rgbd_vo_core::TrackingState parseState(const std::string& state) {
  if (state == "TRACKING") return rgbd_vo_core::TrackingState::TRACKING;
  if (state == "DEGRADED") return rgbd_vo_core::TrackingState::DEGRADED;
  if (state == "LOST") return rgbd_vo_core::TrackingState::LOST;
  return rgbd_vo_core::TrackingState::UNINITIALIZED;
}

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) fields.push_back(field);
  return fields;
}

std::string csvSafe(std::string value) {
  std::replace(value.begin(), value.end(), ',', ';');
  return value;
}

Cloud::Ptr finiteCloud(const Cloud::ConstPtr& input) {
  Cloud::Ptr output(new Cloud);
  if (!input) return output;
  output->reserve(input->size());
  for (const auto& point : *input) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
      output->push_back(point);
    }
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = true;
  return output;
}

std::vector<double> nearestDistances(const Cloud::ConstPtr& source,
                                     const Cloud::ConstPtr& target) {
  std::vector<double> distances;
  if (!source || !target || source->empty() || target->empty()) return distances;
  pcl::KdTreeFLANN<PointT> tree;
  tree.setInputCloud(target);
  distances.reserve(source->size());
  std::vector<int> indices(1);
  std::vector<float> squared(1);
  for (const auto& point : *source) {
    if (tree.nearestKSearch(point, 1, indices, squared) == 1) {
      distances.push_back(std::sqrt(static_cast<double>(squared[0])));
    }
  }
  return distances;
}

}  // namespace

bool MappingConfig::valid(std::string* reason) const {
  auto fail = [reason](const std::string& message) {
    if (reason) *reason = message;
    return false;
  };
  if (!(min_depth_m >= 0.0 && max_depth_m > min_depth_m && depth_scale > 0.0)) return fail("invalid_depth_range_or_scale");
  if (pixel_stride < 1) return fail("invalid_pixel_stride");
  if (!(frame_voxel_size_m > 0.0 && map_voxel_size_m > 0.0 && evaluation_voxel_size_m > 0.0)) return fail("invalid_voxel_size");
  if (color_fusion_mode != "mean") return fail("unsupported_color_fusion_mode");
  if (minimum_observations_per_voxel < 1 || maximum_voxels < 1) return fail("invalid_voxel_limits");
  if (keyframe_min_translation_m < 0.0 || keyframe_min_rotation_deg < 0.0 ||
      keyframe_min_frame_gap < 0 || keyframe_max_frame_gap < std::max(1, keyframe_min_frame_gap)) return fail("invalid_keyframe_thresholds");
  if (minimum_vo_inlier_ratio < 0.0 || minimum_vo_inlier_ratio > 1.0 ||
      maximum_vo_reprojection_rmse_px < 0.0 || association_max_difference_s < 0.0) return fail("invalid_quality_thresholds");
  return true;
}

MappingDatasetReader::MappingDatasetReader(std::filesystem::path dataset_root)
    : root_(std::move(dataset_root)) {}

std::vector<rgbd_vo_core::AssociatedFrame> MappingDatasetReader::associatedRgbd(
    double max_difference_s) const {
  rgbd_vo_core::TumDatasetReader reader(root_);
  std::string reason;
  if (!reader.validate(&reason)) throw std::runtime_error("dataset invalid: " + reason);
  return rgbd_vo_core::TimestampAssociator(max_difference_s).associate(
      reader.readList("rgb.txt"), reader.readList("depth.txt"));
}

std::vector<MappingPose> MappingDatasetReader::readTumTrajectory(
    const std::filesystem::path& path) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("cannot open trajectory: " + path.string());
  std::vector<MappingPose> poses;
  std::string line;
  while (std::getline(stream, line)) {
    if (line.empty() || line.front() == '#') continue;
    std::istringstream parser(line);
    double timestamp, tx, ty, tz, qx, qy, qz, qw;
    if (!(parser >> timestamp >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) continue;
    MappingPose pose;
    pose.frame_index = poses.size();
    pose.timestamp = timestamp;
    pose.T_world_camera = poseFromTum(tx, ty, tz, qx, qy, qz, qw);
    poses.push_back(std::move(pose));
  }
  std::sort(poses.begin(), poses.end(), [](const auto& lhs, const auto& rhs) { return lhs.timestamp < rhs.timestamp; });
  return poses;
}

std::vector<MappingPose> MappingDatasetReader::readVoTrajectoryWithMetrics(
    const std::filesystem::path& trajectory_path,
    const std::filesystem::path& metrics_path) {
  auto poses = readTumTrajectory(trajectory_path);
  std::ifstream stream(metrics_path);
  if (!stream) throw std::runtime_error("cannot open VO metrics: " + metrics_path.string());
  std::string header_line;
  std::getline(stream, header_line);
  const auto header = splitCsv(header_line);
  auto column = [&header](const std::string& name) {
    const auto iterator = std::find(header.begin(), header.end(), name);
    if (iterator == header.end()) throw std::runtime_error("missing VO metrics column: " + name);
    return static_cast<std::size_t>(std::distance(header.begin(), iterator));
  };
  const auto timestamp_column = column("timestamp");
  const auto inlier_column = column("inlier_ratio");
  const auto reprojection_column = column("reprojection_rmse_px");
  const auto state_column = column("tracking_state");
  struct Quality { double timestamp; double inlier; double reprojection; rgbd_vo_core::TrackingState state; };
  std::vector<Quality> qualities;
  std::string line;
  while (std::getline(stream, line)) {
    const auto fields = splitCsv(line);
    if (fields.size() <= std::max({timestamp_column, inlier_column, reprojection_column, state_column})) continue;
    Quality quality;
    quality.timestamp = std::stod(fields[timestamp_column]);
    quality.inlier = fields[inlier_column].empty() ? 1.0 : std::stod(fields[inlier_column]);
    quality.reprojection = fields[reprojection_column].empty() ? 0.0 : std::stod(fields[reprojection_column]);
    quality.state = parseState(fields[state_column]);
    qualities.push_back(quality);
  }
  for (auto& pose : poses) {
    const auto nearest = std::min_element(qualities.begin(), qualities.end(), [&pose](const auto& lhs, const auto& rhs) {
      return std::abs(lhs.timestamp - pose.timestamp) < std::abs(rhs.timestamp - pose.timestamp);
    });
    if (nearest != qualities.end() && std::abs(nearest->timestamp - pose.timestamp) <= 1e-4) {
      pose.vo_inlier_ratio = nearest->inlier;
      pose.vo_reprojection_rmse_px = nearest->reprojection;
      pose.state = nearest->state;
    }
  }
  return poses;
}

std::vector<MappingFrame> MappingDatasetReader::joinFramesAndPoses(
    const std::vector<rgbd_vo_core::AssociatedFrame>& frames,
    const std::vector<MappingPose>& poses, double max_difference_s) {
  std::vector<MappingFrame> result;
  std::set<std::size_t> used;
  for (std::size_t frame_index = 0; frame_index < frames.size(); ++frame_index) {
    const double timestamp = frames[frame_index].rgb.timestamp;
    auto lower = std::lower_bound(poses.begin(), poses.end(), timestamp,
      [](const MappingPose& pose, double value) { return pose.timestamp < value; });
    std::vector<std::size_t> candidates;
    if (lower != poses.end()) candidates.push_back(static_cast<std::size_t>(std::distance(poses.begin(), lower)));
    if (lower != poses.begin()) candidates.push_back(static_cast<std::size_t>(std::distance(poses.begin(), std::prev(lower))));
    std::optional<std::size_t> best;
    double best_difference = std::numeric_limits<double>::infinity();
    for (auto candidate : candidates) {
      const double difference = std::abs(poses[candidate].timestamp - timestamp);
      if (!used.count(candidate) && difference < best_difference) { best = candidate; best_difference = difference; }
    }
    if (!best || best_difference > max_difference_s) continue;
    used.insert(*best);
    MappingFrame frame;
    frame.frame_index = frame_index;
    frame.timestamp = timestamp;
    frame.rgb_path = frames[frame_index].rgb.path;
    frame.depth_path = frames[frame_index].depth.path;
    frame.T_world_camera = poses[*best].T_world_camera;
    frame.state = poses[*best].state;
    frame.vo_inlier_ratio = poses[*best].vo_inlier_ratio;
    frame.vo_reprojection_rmse_px = poses[*best].vo_reprojection_rmse_px;
    result.push_back(std::move(frame));
  }
  return result;
}

RgbdCloudBuilder::RgbdCloudBuilder(CameraModel camera, MappingConfig config)
    : camera_(camera), config_(std::move(config)) {}

std::optional<PointT> RgbdCloudBuilder::backProject(const cv::Mat& color,
                                                     const cv::Mat& depth,
                                                     int u, int v) const {
  if (!camera_.valid() || color.empty() || depth.empty() || color.type() != CV_8UC3 ||
      u < 0 || v < 0 || u >= color.cols || v >= color.rows || u >= depth.cols || v >= depth.rows) return std::nullopt;
  double raw = 0.0;
  if (depth.type() == CV_16UC1) raw = depth.at<std::uint16_t>(v, u);
  else if (depth.type() == CV_32FC1) raw = depth.at<float>(v, u);
  else if (depth.type() == CV_64FC1) raw = depth.at<double>(v, u);
  else return std::nullopt;
  const double z = raw * config_.depth_scale;
  if (!std::isfinite(z) || z < config_.min_depth_m || z > config_.max_depth_m) return std::nullopt;
  PointT point;
  point.x = static_cast<float>((u - camera_.cx) * z / camera_.fx);
  point.y = static_cast<float>((v - camera_.cy) * z / camera_.fy);
  point.z = static_cast<float>(z);
  const auto bgr = color.at<cv::Vec3b>(v, u);
  point.r = bgr[2]; point.g = bgr[1]; point.b = bgr[0];
  return point;
}

CloudBuildResult RgbdCloudBuilder::build(const cv::Mat& color, const cv::Mat& depth) const {
  CloudBuildResult result;
  const auto generation_begin = std::chrono::steady_clock::now();
  if (color.empty() || depth.empty()) return result;
  const int stride = std::max(1, config_.pixel_stride);
  result.source_point_count = static_cast<std::size_t>((color.rows + stride - 1) / stride) *
                              static_cast<std::size_t>((color.cols + stride - 1) / stride);
  result.cloud->reserve(result.source_point_count);
  for (int v = 0; v < color.rows; v += stride) {
    for (int u = 0; u < color.cols; u += stride) {
      const auto point = backProject(color, depth, u, v);
      if (point) result.cloud->push_back(*point);
    }
  }
  result.valid_point_count = result.cloud->size();
  result.generation_ms = elapsedMs(generation_begin, std::chrono::steady_clock::now());
  const auto filter_begin = std::chrono::steady_clock::now();
  if (config_.enable_frame_voxel_filter && !result.cloud->empty()) {
    pcl::VoxelGrid<PointT> filter;
    filter.setInputCloud(result.cloud);
    const float leaf = static_cast<float>(config_.frame_voxel_size_m);
    filter.setLeafSize(leaf, leaf, leaf);
    Cloud::Ptr filtered(new Cloud);
    filter.filter(*filtered);
    result.cloud = filtered;
  }
  result.filtered_point_count = result.cloud->size();
  result.filter_ms = elapsedMs(filter_begin, std::chrono::steady_clock::now());
  return result;
}

MappingKeyframeSelector::MappingKeyframeSelector(MappingConfig config) : config_(std::move(config)) {}

void MappingKeyframeSelector::reset() { last_keyframe_.reset(); }

KeyframeDecision MappingKeyframeSelector::evaluate(const MappingPose& pose) {
  KeyframeDecision decision;
  if (pose.state == rgbd_vo_core::TrackingState::LOST || pose.state == rgbd_vo_core::TrackingState::UNINITIALIZED) {
    decision.reason = "invalid_vo_state"; return decision;
  }
  if (pose.state == rgbd_vo_core::TrackingState::DEGRADED && !config_.accept_degraded_frames) {
    decision.reason = "degraded_rejected"; return decision;
  }
  if (pose.vo_inlier_ratio < config_.minimum_vo_inlier_ratio) {
    decision.reason = "low_vo_inlier_ratio"; return decision;
  }
  if (!std::isfinite(pose.vo_reprojection_rmse_px) ||
      pose.vo_reprojection_rmse_px > config_.maximum_vo_reprojection_rmse_px) {
    decision.reason = "high_vo_reprojection_rmse"; return decision;
  }
  if (!last_keyframe_) {
    decision.accepted = true; decision.reason = "first_frame"; last_keyframe_ = pose; return decision;
  }
  decision.frame_gap = static_cast<int>(pose.frame_index - last_keyframe_->frame_index);
  const Eigen::Isometry3d relative = last_keyframe_->T_world_camera.inverse() * pose.T_world_camera;
  decision.translation_m = relative.translation().norm();
  decision.rotation_deg = rgbd_vo_core::MotionValidator::rotationAngleDeg(relative.rotation());
  if (decision.frame_gap < config_.keyframe_min_frame_gap) { decision.reason = "min_frame_gap"; return decision; }
  if (decision.translation_m >= config_.keyframe_min_translation_m) decision.reason = "translation_threshold";
  else if (decision.rotation_deg >= config_.keyframe_min_rotation_deg) decision.reason = "rotation_threshold";
  else if (decision.frame_gap >= config_.keyframe_max_frame_gap) decision.reason = "max_frame_gap";
  else { decision.reason = "motion_below_threshold"; return decision; }
  decision.accepted = true;
  last_keyframe_ = pose;
  return decision;
}

bool VoxelKey::operator==(const VoxelKey& other) const {
  return ix == other.ix && iy == other.iy && iz == other.iz;
}

bool VoxelKey::operator<(const VoxelKey& other) const {
  if (ix != other.ix) return ix < other.ix;
  if (iy != other.iy) return iy < other.iy;
  return iz < other.iz;
}

std::size_t VoxelKeyHash::operator()(const VoxelKey& key) const noexcept {
  auto mix = [](std::uint64_t value) {
    value ^= value >> 30; value *= 0xbf58476d1ce4e5b9ULL;
    value ^= value >> 27; value *= 0x94d049bb133111ebULL;
    return value ^ (value >> 31);
  };
  const auto x = mix(static_cast<std::uint64_t>(key.ix));
  const auto y = mix(static_cast<std::uint64_t>(key.iy) + 0x9e3779b97f4a7c15ULL);
  const auto z = mix(static_cast<std::uint64_t>(key.iz) + 0x3c6ef372fe94f82aULL);
  return static_cast<std::size_t>(x ^ (y << 1) ^ (z >> 1));
}

void VoxelAccumulator::add(const PointT& point, std::size_t keyframe_id) {
  sum_x += point.x; sum_y += point.y; sum_z += point.z;
  sum_r += point.r; sum_g += point.g; sum_b += point.b;
  ++observation_count;
  last_keyframe_id = keyframe_id;
}

PointT VoxelAccumulator::meanPoint() const {
  PointT point;
  if (observation_count == 0) return point;
  const double count = static_cast<double>(observation_count);
  point.x = static_cast<float>(sum_x / count);
  point.y = static_cast<float>(sum_y / count);
  point.z = static_cast<float>(sum_z / count);
  point.r = static_cast<std::uint8_t>(std::llround(static_cast<double>(sum_r) / count));
  point.g = static_cast<std::uint8_t>(std::llround(static_cast<double>(sum_g) / count));
  point.b = static_cast<std::uint8_t>(std::llround(static_cast<double>(sum_b) / count));
  return point;
}

IncrementalVoxelMap::IncrementalVoxelMap(double voxel_size_m, std::size_t maximum_voxels)
    : voxel_size_m_(voxel_size_m), maximum_voxels_(maximum_voxels) {
  if (!(voxel_size_m_ > 0.0) || maximum_voxels_ == 0) throw std::invalid_argument("invalid voxel map configuration");
}

std::optional<VoxelKey> IncrementalVoxelMap::keyForPoint(const PointT& point) const {
  if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) return std::nullopt;
  const double values[3] = {std::floor(point.x / voxel_size_m_), std::floor(point.y / voxel_size_m_),
                            std::floor(point.z / voxel_size_m_)};
  for (double value : values) {
    if (value < static_cast<double>(std::numeric_limits<std::int64_t>::min()) ||
        value > static_cast<double>(std::numeric_limits<std::int64_t>::max())) return std::nullopt;
  }
  return VoxelKey{static_cast<std::int64_t>(values[0]), static_cast<std::int64_t>(values[1]),
                  static_cast<std::int64_t>(values[2])};
}

IntegrationResult IncrementalVoxelMap::integrate(const Cloud::ConstPtr& cloud,
                                                  std::size_t keyframe_id) {
  IntegrationResult result;
  if (!cloud) { result.success = false; result.failure_reason = "null_cloud"; return result; }
  result.input_points = cloud->size();
  std::unordered_set<VoxelKey, VoxelKeyHash> new_keys;
  for (const auto& point : *cloud) {
    const auto key = keyForPoint(point);
    if (key && voxels_.find(*key) == voxels_.end()) new_keys.insert(*key);
  }
  if (voxels_.size() + new_keys.size() > maximum_voxels_) {
    result.success = false; result.failure_reason = "maximum_voxel_limit_exceeded";
    result.total_voxels = voxels_.size(); return result;
  }
  for (const auto& point : *cloud) {
    const auto key = keyForPoint(point);
    if (!key) continue;
    const bool existed = voxels_.find(*key) != voxels_.end();
    voxels_[*key].add(point, keyframe_id);
    existed ? ++result.updated_voxels : ++result.new_voxels;
  }
  result.total_voxels = voxels_.size();
  return result;
}

std::vector<std::pair<VoxelKey, VoxelAccumulator>> IncrementalVoxelMap::sortedVoxels() const {
  std::vector<std::pair<VoxelKey, VoxelAccumulator>> output(voxels_.begin(), voxels_.end());
  std::sort(output.begin(), output.end(), [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });
  return output;
}

Cloud::Ptr IncrementalVoxelMap::toCloud(std::uint64_t minimum_observations) const {
  Cloud::Ptr cloud(new Cloud);
  const auto sorted = sortedVoxels();
  cloud->reserve(sorted.size());
  for (const auto& [key, accumulator] : sorted) {
    (void)key;
    if (accumulator.observation_count >= minimum_observations) cloud->push_back(accumulator.meanPoint());
  }
  cloud->width = static_cast<std::uint32_t>(cloud->size());
  cloud->height = 1;
  cloud->is_dense = true;
  return cloud;
}

MapFusionPipeline::MapFusionPipeline(CameraModel camera, MappingConfig config)
    : camera_(camera), config_(std::move(config)) {}

Cloud::Ptr MapFusionPipeline::transformCloud(const Cloud::ConstPtr& cloud,
                                              const Eigen::Isometry3d& T_world_camera) {
  Cloud::Ptr transformed(new Cloud);
  if (!cloud || !T_world_camera.matrix().allFinite()) return transformed;
  pcl::transformPointCloud(*cloud, *transformed, T_world_camera.matrix().cast<float>());
  return transformed;
}

MapBuildResult MapFusionPipeline::build(
    const std::vector<MappingFrame>& frames,
    const std::optional<std::vector<std::size_t>>& fixed_keyframe_indices) {
  MapBuildResult result;
  std::string config_reason;
  if (!camera_.valid() || !config_.valid(&config_reason)) {
    result.failure_reason = camera_.valid() ? config_reason : "invalid_camera"; return result;
  }
  const auto build_begin = std::chrono::steady_clock::now();
  RgbdCloudBuilder builder(camera_, config_);
  MappingKeyframeSelector selector(config_);
  IncrementalVoxelMap map(config_.map_voxel_size_m, config_.maximum_voxels);
  std::set<std::size_t> fixed;
  if (fixed_keyframe_indices) fixed.insert(fixed_keyframe_indices->begin(), fixed_keyframe_indices->end());
  for (const auto& frame : frames) {
    const auto frame_begin = std::chrono::steady_clock::now();
    MappingPose pose{frame.frame_index, frame.timestamp, frame.T_world_camera, frame.state,
                     frame.vo_inlier_ratio, frame.vo_reprojection_rmse_px};
    KeyframeDecision decision;
    if (fixed_keyframe_indices) {
      decision.accepted = fixed.count(frame.frame_index) != 0;
      decision.reason = decision.accepted ? "fixed_keyframe_index" : "not_in_fixed_keyframes";
    } else decision = selector.evaluate(pose);
    MappingFrameMetrics metrics;
    metrics.frame_index = frame.frame_index; metrics.timestamp = frame.timestamp;
    metrics.keyframe = decision.accepted; metrics.decision_reason = decision.reason;
    metrics.translation_from_previous_keyframe_m = decision.translation_m;
    metrics.rotation_from_previous_keyframe_deg = decision.rotation_deg;
    if (!decision.accepted) { result.frame_metrics.push_back(metrics); continue; }
    const cv::Mat color = cv::imread(frame.rgb_path.string(), cv::IMREAD_COLOR);
    const cv::Mat depth = cv::imread(frame.depth_path.string(), cv::IMREAD_UNCHANGED);
    if (color.empty() || depth.empty()) { result.failure_reason = "image_read_failed"; return result; }
    const auto build = builder.build(color, depth);
    metrics.source_point_count = build.source_point_count;
    metrics.valid_point_count = build.valid_point_count;
    metrics.frame_filtered_point_count = build.filtered_point_count;
    metrics.cloud_generation_ms = build.generation_ms;
    metrics.frame_filter_ms = build.filter_ms;
    const auto transform_begin = std::chrono::steady_clock::now();
    auto transformed = transformCloud(build.cloud, frame.T_world_camera);
    metrics.transform_ms = elapsedMs(transform_begin, std::chrono::steady_clock::now());
    metrics.transformed_point_count = transformed->size();
    const auto integration_begin = std::chrono::steady_clock::now();
    const auto integration = map.integrate(transformed, result.keyframes.size());
    metrics.voxel_integration_ms = elapsedMs(integration_begin, std::chrono::steady_clock::now());
    if (!integration.success) { result.failure_reason = integration.failure_reason; return result; }
    metrics.new_voxels = integration.new_voxels;
    metrics.updated_voxels = integration.updated_voxels;
    metrics.total_map_voxels = integration.total_voxels;
    metrics.process_rss_kb = processRssKb();
    metrics.total_mapping_ms = elapsedMs(frame_begin, std::chrono::steady_clock::now());
    result.raw_fused_point_count += transformed->size();
    result.peak_voxel_count = std::max(result.peak_voxel_count, map.size());
    result.peak_rss_kb = std::max(result.peak_rss_kb, metrics.process_rss_kb);
    result.keyframes.push_back(pose);
    result.frame_metrics.push_back(metrics);
  }
  result.map = map.toCloud(config_.minimum_observations_per_voxel);
  result.build_time_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - build_begin).count();
  result.success = !result.map->empty() && !result.keyframes.empty();
  if (!result.success) result.failure_reason = "empty_map_or_no_keyframes";
  return result;
}

bool MapSerializer::savePcdAscii(const std::filesystem::path& path,
                                 const Cloud::ConstPtr& cloud, std::string* reason) {
  if (!cloud || cloud->empty()) { if (reason) *reason = "empty_cloud"; return false; }
  if (pcl::io::savePCDFileASCII(path.string(), *cloud) != 0) { if (reason) *reason = "pcd_save_failed"; return false; }
  return true;
}

bool MapSerializer::savePlyAscii(const std::filesystem::path& path,
                                 const Cloud::ConstPtr& cloud, std::string* reason) {
  if (!cloud || cloud->empty()) { if (reason) *reason = "empty_cloud"; return false; }
  if (pcl::io::savePLYFileASCII(path.string(), *cloud) != 0) { if (reason) *reason = "ply_save_failed"; return false; }
  return true;
}

Cloud::Ptr MapSerializer::loadPcd(const std::filesystem::path& path, std::string* reason) {
  Cloud::Ptr cloud(new Cloud);
  if (pcl::io::loadPCDFile(path.string(), *cloud) != 0) { if (reason) *reason = "pcd_load_failed"; cloud->clear(); }
  return cloud;
}

DistanceStatistics MapConsistencyEvaluator::statistics(const std::vector<double>& distances) {
  DistanceStatistics output;
  if (distances.empty()) return output;
  const double sum = std::accumulate(distances.begin(), distances.end(), 0.0);
  double squared_sum = 0.0;
  for (double value : distances) squared_sum += value * value;
  output.mean = sum / distances.size();
  output.rmse = std::sqrt(squared_sum / distances.size());
  output.median = percentile(distances, 0.5);
  output.p90 = percentile(distances, 0.9);
  output.p95 = percentile(distances, 0.95);
  output.max = *std::max_element(distances.begin(), distances.end());
  return output;
}

MapBounds MapConsistencyEvaluator::bounds(const Cloud::ConstPtr& cloud) {
  MapBounds output;
  if (!cloud || cloud->empty()) return output;
  output.minimum = Eigen::Vector3d(cloud->front().x, cloud->front().y, cloud->front().z);
  output.maximum = output.minimum;
  for (const auto& point : *cloud) {
    output.minimum = output.minimum.cwiseMin(Eigen::Vector3d(point.x, point.y, point.z));
    output.maximum = output.maximum.cwiseMax(Eigen::Vector3d(point.x, point.y, point.z));
  }
  const auto extent = output.maximum - output.minimum;
  output.volume_m3 = extent.x() * extent.y() * extent.z();
  return output;
}

MapEvaluationResult MapConsistencyEvaluator::evaluate(
    const Cloud::ConstPtr& estimated_input, const Cloud::ConstPtr& reference_input,
    const std::vector<double>& thresholds) {
  MapEvaluationResult result;
  auto estimated = finiteCloud(estimated_input);
  auto reference = finiteCloud(reference_input);
  result.estimated_points = estimated->size(); result.reference_points = reference->size();
  if (estimated->empty() || reference->empty()) { result.failure_reason = "empty_map"; return result; }
  const auto forward = nearestDistances(estimated, reference);
  const auto reverse = nearestDistances(reference, estimated);
  if (forward.size() != estimated->size() || reverse.size() != reference->size()) {
    result.failure_reason = "nearest_neighbor_search_failed"; return result;
  }
  result.estimated_to_reference = statistics(forward);
  result.reference_to_estimated = statistics(reverse);
  std::vector<double> symmetric = forward;
  symmetric.insert(symmetric.end(), reverse.begin(), reverse.end());
  result.symmetric = statistics(symmetric);
  result.chamfer_style_mean_m = result.estimated_to_reference.mean + result.reference_to_estimated.mean;
  for (double threshold : thresholds) {
    const double precision = static_cast<double>(std::count_if(forward.begin(), forward.end(),
      [threshold](double distance) { return distance <= threshold; })) / forward.size();
    const double recall = static_cast<double>(std::count_if(reverse.begin(), reverse.end(),
      [threshold](double distance) { return distance <= threshold; })) / reverse.size();
    const double fscore = precision + recall > 0.0 ? 2.0 * precision * recall / (precision + recall) : 0.0;
    result.fscores.push_back({threshold, precision, recall, fscore});
  }
  result.estimated_bounds = bounds(estimated);
  result.reference_bounds = bounds(reference);
  result.success = true;
  return result;
}

Eigen::Isometry3d trajectorySe3Alignment(const std::vector<MappingPose>& estimated,
                                         const std::vector<MappingPose>& groundtruth,
                                         double max_difference_s) {
  std::vector<std::pair<std::size_t, std::size_t>> pairs;
  std::set<std::size_t> used;
  for (std::size_t i = 0; i < estimated.size(); ++i) {
    std::optional<std::size_t> best;
    double best_difference = std::numeric_limits<double>::infinity();
    for (std::size_t j = 0; j < groundtruth.size(); ++j) {
      const double difference = std::abs(estimated[i].timestamp - groundtruth[j].timestamp);
      if (!used.count(j) && difference < best_difference) { best = j; best_difference = difference; }
    }
    if (best && best_difference <= max_difference_s) { pairs.emplace_back(i, *best); used.insert(*best); }
  }
  if (pairs.size() < 3) throw std::runtime_error("insufficient trajectory pairs for SE3 alignment");
  Eigen::Vector3d source_center = Eigen::Vector3d::Zero(), target_center = Eigen::Vector3d::Zero();
  for (const auto& [i, j] : pairs) {
    source_center += estimated[i].T_world_camera.translation();
    target_center += groundtruth[j].T_world_camera.translation();
  }
  source_center /= pairs.size(); target_center /= pairs.size();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto& [i, j] : pairs) {
    covariance += (estimated[i].T_world_camera.translation() - source_center) *
                  (groundtruth[j].T_world_camera.translation() - target_center).transpose();
  }
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d correction = Eigen::Matrix3d::Identity();
  if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0) correction(2, 2) = -1.0;
  Eigen::Isometry3d alignment = Eigen::Isometry3d::Identity();
  alignment.linear() = svd.matrixV() * correction * svd.matrixU().transpose();
  alignment.translation() = target_center - alignment.rotation() * source_center;
  return alignment;
}

std::size_t processRssKb() {
  std::ifstream stream("/proc/self/status");
  std::string key;
  while (stream >> key) {
    if (key == "VmRSS:") { std::size_t value; std::string unit; stream >> value >> unit; return value; }
    std::string rest; std::getline(stream, rest);
  }
  return 0;
}

bool writeFrameMetricsCsv(const std::filesystem::path& path,
                          const std::vector<MappingFrameMetrics>& metrics) {
  std::ofstream stream(path);
  if (!stream) return false;
  stream << "frame_index,timestamp,keyframe,decision_reason,translation_from_previous_keyframe_m,rotation_from_previous_keyframe_deg,"
            "source_point_count,valid_point_count,frame_filtered_point_count,transformed_point_count,new_voxels,updated_voxels,"
            "total_map_voxels,cloud_generation_ms,frame_filter_ms,transform_ms,voxel_integration_ms,total_mapping_ms,process_rss_kb\n";
  stream << std::setprecision(12);
  for (const auto& m : metrics) {
    stream << m.frame_index << ',' << m.timestamp << ',' << (m.keyframe ? 1 : 0) << ',' << csvSafe(m.decision_reason) << ','
           << m.translation_from_previous_keyframe_m << ',' << m.rotation_from_previous_keyframe_deg << ','
           << m.source_point_count << ',' << m.valid_point_count << ',' << m.frame_filtered_point_count << ','
           << m.transformed_point_count << ',' << m.new_voxels << ',' << m.updated_voxels << ',' << m.total_map_voxels << ','
           << m.cloud_generation_ms << ',' << m.frame_filter_ms << ',' << m.transform_ms << ',' << m.voxel_integration_ms << ','
           << m.total_mapping_ms << ',' << m.process_rss_kb << '\n';
  }
  return true;
}

bool writeKeyframesCsv(const std::filesystem::path& path,
                       const std::vector<MappingFrameMetrics>& metrics, bool accepted) {
  std::ofstream stream(path);
  if (!stream) return false;
  stream << "frame_index,timestamp,accepted,reason,translation_m,rotation_deg,total_map_voxels\n";
  stream << std::setprecision(12);
  for (const auto& m : metrics) {
    if (m.keyframe != accepted) continue;
    stream << m.frame_index << ',' << m.timestamp << ',' << (m.keyframe ? 1 : 0) << ',' << csvSafe(m.decision_reason)
           << ',' << m.translation_from_previous_keyframe_m << ',' << m.rotation_from_previous_keyframe_deg << ','
           << m.total_map_voxels << '\n';
  }
  return true;
}

bool writeKeyframeTrajectory(const std::filesystem::path& path,
                             const std::vector<MappingPose>& keyframes) {
  std::vector<rgbd_vo_core::TrajectoryPose> trajectory;
  for (const auto& keyframe : keyframes) trajectory.push_back(
      {keyframe.timestamp, keyframe.T_world_camera, keyframe.state, 0});
  return rgbd_vo_core::TrajectoryWriter::writeTum(path, trajectory);
}

}  // namespace rgbd_mapping_core
