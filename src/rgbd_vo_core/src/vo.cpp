#include "rgbd_vo_core/vo.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <Eigen/SVD>

namespace rgbd_vo_core {
namespace {

double percentile(std::vector<double> values, double fraction) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(values.begin(), values.end());
  const double index = fraction * static_cast<double>(values.size() - 1);
  const auto lower = static_cast<std::size_t>(std::floor(index));
  const auto upper = static_cast<std::size_t>(std::ceil(index));
  const double weight = index - static_cast<double>(lower);
  return values[lower] * (1.0 - weight) + values[upper] * weight;
}

cv::Mat cameraMatrix(const CameraModel& camera) {
  return (cv::Mat_<double>(3, 3) << camera.fx, 0.0, camera.cx,
          0.0, camera.fy, camera.cy, 0.0, 0.0, 1.0);
}

std::string csvSafe(std::string value) {
  std::replace(value.begin(), value.end(), ',', ';');
  std::replace(value.begin(), value.end(), '\n', ' ');
  return value;
}

}  // namespace

std::string toString(TrackingState state) {
  switch (state) {
    case TrackingState::UNINITIALIZED: return "UNINITIALIZED";
    case TrackingState::TRACKING: return "TRACKING";
    case TrackingState::DEGRADED: return "DEGRADED";
    case TrackingState::LOST: return "LOST";
  }
  return "UNKNOWN";
}

TumDatasetReader::TumDatasetReader(std::filesystem::path dataset_root)
    : root_(std::move(dataset_root)) {}

std::vector<TimedPath> TumDatasetReader::readList(const std::string& filename) const {
  const auto list_path = root_ / filename;
  std::ifstream stream(list_path);
  if (!stream) throw std::runtime_error("cannot_open_" + list_path.string());
  std::vector<TimedPath> entries;
  std::string line;
  while (std::getline(stream, line)) {
    if (line.empty() || line.front() == '#') continue;
    std::istringstream parser(line);
    TimedPath entry;
    std::string relative_path;
    if (!(parser >> entry.timestamp >> relative_path)) continue;
    entry.path = root_ / relative_path;
    entries.push_back(std::move(entry));
  }
  std::sort(entries.begin(), entries.end(), [](const auto& lhs, const auto& rhs) {
    return lhs.timestamp < rhs.timestamp;
  });
  return entries;
}

bool TumDatasetReader::validate(std::string* reason) const {
  for (const auto* name : {"rgb.txt", "depth.txt"}) {
    if (!std::filesystem::is_regular_file(root_ / name)) {
      if (reason) *reason = std::string("missing_") + name;
      return false;
    }
  }
  try {
    const auto rgb = readList("rgb.txt");
    const auto depth = readList("depth.txt");
    if (rgb.empty() || depth.empty()) {
      if (reason) *reason = "empty_rgb_or_depth_list";
      return false;
    }
    if (!std::filesystem::is_regular_file(rgb.front().path) ||
        !std::filesystem::is_regular_file(depth.front().path)) {
      if (reason) *reason = "referenced_image_missing";
      return false;
    }
  } catch (const std::exception& error) {
    if (reason) *reason = error.what();
    return false;
  }
  return true;
}

TimestampAssociator::TimestampAssociator(double max_difference_seconds)
    : max_difference_seconds_(max_difference_seconds) {
  if (!(max_difference_seconds_ >= 0.0)) {
    throw std::invalid_argument("association threshold must be nonnegative");
  }
}

std::vector<AssociatedFrame> TimestampAssociator::associate(
    const std::vector<TimedPath>& rgb, const std::vector<TimedPath>& depth) const {
  struct Candidate { double difference; std::size_t rgb_index; std::size_t depth_index; };
  std::vector<Candidate> candidates;
  for (std::size_t i = 0; i < rgb.size(); ++i) {
    const auto lower = std::lower_bound(depth.begin(), depth.end(), rgb[i].timestamp,
      [](const TimedPath& item, double timestamp) { return item.timestamp < timestamp; });
    if (lower != depth.end()) {
      const auto j = static_cast<std::size_t>(std::distance(depth.begin(), lower));
      const double difference = std::abs(rgb[i].timestamp - depth[j].timestamp);
      if (difference <= max_difference_seconds_) candidates.push_back({difference, i, j});
    }
    if (lower != depth.begin()) {
      const auto previous = std::prev(lower);
      const auto j = static_cast<std::size_t>(std::distance(depth.begin(), previous));
      const double difference = std::abs(rgb[i].timestamp - depth[j].timestamp);
      if (difference <= max_difference_seconds_) candidates.push_back({difference, i, j});
    }
  }
  std::sort(candidates.begin(), candidates.end(), [](const Candidate& lhs, const Candidate& rhs) {
    if (lhs.difference != rhs.difference) return lhs.difference < rhs.difference;
    if (lhs.rgb_index != rhs.rgb_index) return lhs.rgb_index < rhs.rgb_index;
    return lhs.depth_index < rhs.depth_index;
  });
  std::set<std::size_t> used_rgb;
  std::set<std::size_t> used_depth;
  std::vector<AssociatedFrame> result;
  for (const auto& candidate : candidates) {
    if (used_rgb.count(candidate.rgb_index) || used_depth.count(candidate.depth_index)) continue;
    used_rgb.insert(candidate.rgb_index);
    used_depth.insert(candidate.depth_index);
    result.push_back({rgb[candidate.rgb_index], depth[candidate.depth_index], candidate.difference});
  }
  std::sort(result.begin(), result.end(), [](const auto& lhs, const auto& rhs) {
    return lhs.rgb.timestamp < rhs.rgb.timestamp;
  });
  return result;
}

OrbFeatureExtractor::OrbFeatureExtractor(OrbConfig config)
    : config_(config), orb_(cv::ORB::create(config.nfeatures, config.scale_factor,
        config.nlevels, config.edge_threshold, config.first_level, config.wta_k,
        static_cast<cv::ORB::ScoreType>(config.score_type), config.patch_size,
        config.fast_threshold)) {}

FeatureFrame OrbFeatureExtractor::extract(const FrameData& frame) const {
  FeatureFrame output;
  output.timestamp = frame.timestamp;
  if (frame.color.empty()) return output;
  cv::Mat gray;
  if (frame.color.channels() == 1) gray = frame.color;
  else if (frame.color.channels() == 3) cv::cvtColor(frame.color, gray, cv::COLOR_BGR2GRAY);
  else if (frame.color.channels() == 4) cv::cvtColor(frame.color, gray, cv::COLOR_BGRA2GRAY);
  else return output;
  cv::Mat processed = gray;
  if (config_.use_clahe) {
    processed = cv::Mat();
    cv::createCLAHE(config_.clahe_clip_limit)->apply(gray, processed);
  }
  orb_->detectAndCompute(processed, cv::noArray(), output.keypoints, output.descriptors);
  output.valid_depth_mask.assign(output.keypoints.size(), 0);
  return output;
}

cv::Mat OrbFeatureExtractor::drawKeypoints(const cv::Mat& color,
                                            const FeatureFrame& features) const {
  cv::Mat output;
  if (!color.empty()) cv::drawKeypoints(color, features.keypoints, output, cv::Scalar(0, 255, 0));
  return output;
}

FeatureMatcher::FeatureMatcher(MatcherConfig config) : config_(config) {}

std::vector<cv::DMatch> FeatureMatcher::ratioFilter(
    const std::vector<std::vector<cv::DMatch>>& knn, float ratio, int max_distance) {
  std::vector<cv::DMatch> filtered;
  for (const auto& neighbors : knn) {
    if (neighbors.size() < 2) continue;
    const auto& best = neighbors[0];
    const auto& second = neighbors[1];
    if (best.distance <= static_cast<float>(max_distance) && best.distance < ratio * second.distance) {
      filtered.push_back(best);
    }
  }
  return filtered;
}

std::vector<cv::DMatch> FeatureMatcher::mutualFilter(
    const std::vector<cv::DMatch>& forward, const std::vector<cv::DMatch>& reverse) {
  std::set<std::pair<int, int>> reverse_pairs;
  for (const auto& match : reverse) reverse_pairs.emplace(match.trainIdx, match.queryIdx);
  std::vector<cv::DMatch> output;
  for (const auto& match : forward) {
    if (reverse_pairs.count({match.queryIdx, match.trainIdx})) output.push_back(match);
  }
  return output;
}

std::vector<cv::DMatch> FeatureMatcher::removeDuplicates(const std::vector<cv::DMatch>& matches) {
  auto sorted = matches;
  std::sort(sorted.begin(), sorted.end(), [](const auto& lhs, const auto& rhs) {
    return lhs.distance < rhs.distance;
  });
  std::set<int> queries;
  std::set<int> trains;
  std::vector<cv::DMatch> output;
  for (const auto& match : sorted) {
    if (queries.count(match.queryIdx) || trains.count(match.trainIdx)) continue;
    queries.insert(match.queryIdx);
    trains.insert(match.trainIdx);
    output.push_back(match);
  }
  return output;
}

MatchResult FeatureMatcher::match(const FeatureFrame& previous,
                                  const FeatureFrame& current) const {
  MatchResult result;
  if (previous.descriptors.empty() || current.descriptors.empty()) return result;
  cv::BFMatcher matcher(cv::NORM_HAMMING, false);
  std::vector<std::vector<cv::DMatch>> forward_knn;
  matcher.knnMatch(previous.descriptors, current.descriptors, forward_knn, 2);
  result.raw_match_count = static_cast<int>(forward_knn.size());
  auto forward = ratioFilter(forward_knn, config_.ratio_threshold, config_.max_hamming_distance);
  result.ratio_test_match_count = static_cast<int>(forward.size());
  if (config_.use_mutual_check) {
    std::vector<std::vector<cv::DMatch>> reverse_knn;
    matcher.knnMatch(current.descriptors, previous.descriptors, reverse_knn, 2);
    auto reverse = ratioFilter(reverse_knn, config_.ratio_threshold, config_.max_hamming_distance);
    forward = mutualFilter(forward, reverse);
  }
  result.matches = removeDuplicates(forward);
  result.mutual_match_count = static_cast<int>(result.matches.size());
  return result;
}

DepthCorrespondenceBuilder::DepthCorrespondenceBuilder(DepthConfig config) : config_(config) {}

std::optional<double> DepthCorrespondenceBuilder::sampleNearest(
    const cv::Mat& depth, const cv::Point2f& pixel) const {
  if (depth.empty() || !std::isfinite(pixel.x) || !std::isfinite(pixel.y)) return std::nullopt;
  const int x = cvRound(pixel.x);
  const int y = cvRound(pixel.y);
  if (x < 0 || y < 0 || x >= depth.cols || y >= depth.rows) return std::nullopt;
  double raw = 0.0;
  if (depth.type() == CV_16UC1) raw = depth.at<std::uint16_t>(y, x);
  else if (depth.type() == CV_32FC1) raw = depth.at<float>(y, x);
  else if (depth.type() == CV_64FC1) raw = depth.at<double>(y, x);
  else return std::nullopt;
  const double meters = raw * config_.depth_scale;
  if (!std::isfinite(meters) || meters < config_.min_depth || meters > config_.max_depth) {
    return std::nullopt;
  }
  return meters;
}

MatchResult DepthCorrespondenceBuilder::build(
    const MatchResult& matched, const FeatureFrame& previous, const FeatureFrame& current,
    const cv::Mat& previous_depth, const CameraModel& camera) const {
  MatchResult output = matched;
  output.points_previous_3d.clear();
  output.points_current_2d.clear();
  output.depth_filtered_count = 0;
  if (!camera.valid()) return output;
  for (const auto& match : matched.matches) {
    if (match.queryIdx < 0 || match.trainIdx < 0 ||
        static_cast<std::size_t>(match.queryIdx) >= previous.keypoints.size() ||
        static_cast<std::size_t>(match.trainIdx) >= current.keypoints.size()) {
      ++output.depth_filtered_count;
      continue;
    }
    const auto& previous_pixel = previous.keypoints[match.queryIdx].pt;
    const auto& current_pixel = current.keypoints[match.trainIdx].pt;
    if (current_pixel.x < 0 || current_pixel.y < 0 || current_pixel.x >= camera.width ||
        current_pixel.y >= camera.height) {
      ++output.depth_filtered_count;
      continue;
    }
    const auto depth = sampleNearest(previous_depth, previous_pixel);
    if (!depth) {
      ++output.depth_filtered_count;
      continue;
    }
    const double x = (previous_pixel.x - camera.cx) * *depth / camera.fx;
    const double y = (previous_pixel.y - camera.cy) * *depth / camera.fy;
    output.points_previous_3d.emplace_back(static_cast<float>(x), static_cast<float>(y),
                                           static_cast<float>(*depth));
    output.points_current_2d.push_back(current_pixel);
  }
  output.valid_depth_correspondence_count = static_cast<int>(output.points_previous_3d.size());
  return output;
}

PnPPoseEstimator::PnPPoseEstimator(PnPConfig config) : config_(config) {}

PoseEstimate PnPPoseEstimator::estimate(
    const std::vector<cv::Point3f>& points_previous_3d,
    const std::vector<cv::Point2f>& points_current_2d,
    const CameraModel& camera) const {
  PoseEstimate result;
  if (points_previous_3d.size() != points_current_2d.size()) {
    result.failure_reason = "correspondence_size_mismatch";
    return result;
  }
  if (points_previous_3d.size() < static_cast<std::size_t>(config_.min_correspondences)) {
    result.failure_reason = "insufficient_correspondences";
    return result;
  }
  if (!camera.valid()) {
    result.failure_reason = "invalid_camera_model";
    return result;
  }
  cv::setRNGSeed(static_cast<int>(config_.random_seed));
  cv::Mat rvec, tvec, inliers;
  const cv::Mat K = cameraMatrix(camera);
  bool solved = false;
  try {
    solved = cv::solvePnPRansac(points_previous_3d, points_current_2d, K, cv::noArray(),
      rvec, tvec, false, config_.ransac_iterations, config_.reprojection_error_px,
      config_.confidence, inliers, config_.pnp_method);
  } catch (const cv::Exception& error) {
    result.failure_reason = std::string("pnp_exception:") + error.what();
    return result;
  }
  if (!solved || rvec.empty() || tvec.empty()) {
    result.failure_reason = "pnp_failed";
    return result;
  }
  result.inlier_indices.reserve(static_cast<std::size_t>(inliers.rows));
  for (int row = 0; row < inliers.rows; ++row) result.inlier_indices.push_back(inliers.at<int>(row));
  result.inlier_count = static_cast<int>(result.inlier_indices.size());
  result.inlier_ratio = static_cast<double>(result.inlier_count) /
      static_cast<double>(points_previous_3d.size());
  if (result.inlier_count < config_.min_inliers) {
    result.failure_reason = "insufficient_inliers";
    return result;
  }
  if (result.inlier_ratio < config_.min_inlier_ratio) {
    result.failure_reason = "low_inlier_ratio";
    return result;
  }
  if (config_.enable_refine_lm) {
    std::vector<cv::Point3f> inlier_object;
    std::vector<cv::Point2f> inlier_image;
    for (int index : result.inlier_indices) {
      inlier_object.push_back(points_previous_3d.at(static_cast<std::size_t>(index)));
      inlier_image.push_back(points_current_2d.at(static_cast<std::size_t>(index)));
    }
    if (inlier_object.size() >= 4) cv::solvePnPRefineLM(inlier_object, inlier_image, K, cv::noArray(), rvec, tvec);
  }
  result.reprojection = reprojectionStatistics(points_previous_3d, points_current_2d,
                                                result.inlier_indices, rvec, tvec, K);
  cv::Mat rotation_cv;
  cv::Rodrigues(rvec, rotation_cv);
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;
  for (int row = 0; row < 3; ++row) {
    translation(row) = tvec.at<double>(row);
    for (int column = 0; column < 3; ++column) rotation(row, column) = rotation_cv.at<double>(row, column);
  }
  result.T_current_previous = Eigen::Isometry3d::Identity();
  result.T_current_previous.linear() = rotation;
  result.T_current_previous.translation() = translation;
  if (!MotionValidator::validRotation(rotation) || !result.T_current_previous.matrix().allFinite()) {
    result.failure_reason = "invalid_pnp_transform";
    return result;
  }
  result.success = true;
  return result;
}

ReprojectionStatistics PnPPoseEstimator::reprojectionStatistics(
    const std::vector<cv::Point3f>& object_points,
    const std::vector<cv::Point2f>& image_points,
    const std::vector<int>& inliers, const cv::Mat& rvec, const cv::Mat& tvec,
    const cv::Mat& camera_matrix) {
  ReprojectionStatistics result;
  if (inliers.empty()) return result;
  std::vector<cv::Point3f> selected_object;
  std::vector<cv::Point2f> selected_image;
  for (int index : inliers) {
    selected_object.push_back(object_points.at(static_cast<std::size_t>(index)));
    selected_image.push_back(image_points.at(static_cast<std::size_t>(index)));
  }
  std::vector<cv::Point2f> projected;
  cv::projectPoints(selected_object, rvec, tvec, camera_matrix, cv::noArray(), projected);
  std::vector<double> errors;
  double squared_sum = 0.0;
  for (std::size_t i = 0; i < projected.size(); ++i) {
    const double error = cv::norm(projected[i] - selected_image[i]);
    errors.push_back(error);
    squared_sum += error * error;
  }
  result.rmse = std::sqrt(squared_sum / static_cast<double>(errors.size()));
  result.median = percentile(errors, 0.5);
  result.p95 = percentile(errors, 0.95);
  return result;
}

MotionValidator::MotionValidator(MotionConfig config) : config_(config) {}

bool MotionValidator::validRotation(const Eigen::Matrix3d& rotation,
                                    double orthogonality_tolerance,
                                    double determinant_tolerance) {
  if (!rotation.allFinite()) return false;
  const double orthogonality_error = (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm();
  return orthogonality_error <= orthogonality_tolerance &&
         std::abs(rotation.determinant() - 1.0) <= determinant_tolerance;
}

double MotionValidator::rotationAngleDeg(const Eigen::Matrix3d& rotation) {
  const double cosine = std::clamp((rotation.trace() - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(cosine) * 180.0 / std::acos(-1.0);
}

bool MotionValidator::validate(const PoseEstimate& estimate, std::string* reason) const {
  auto reject = [reason](const std::string& message) {
    if (reason) *reason = message;
    return false;
  };
  if (!estimate.success) return reject(estimate.failure_reason.empty() ? "pnp_unsuccessful" : estimate.failure_reason);
  if (!estimate.T_current_previous.matrix().allFinite()) return reject("non_finite_transform");
  if (!validRotation(estimate.T_current_previous.rotation(), config_.rotation_orthogonality_tolerance,
                     config_.determinant_tolerance)) return reject("invalid_rotation");
  if (estimate.inlier_count < config_.min_inliers) return reject("insufficient_inliers");
  if (estimate.inlier_ratio < config_.min_inlier_ratio) return reject("low_inlier_ratio");
  if (!std::isfinite(estimate.reprojection.rmse) ||
      estimate.reprojection.rmse > config_.max_reprojection_rmse_px) return reject("high_reprojection_error");
  if (estimate.T_current_previous.translation().norm() > config_.max_translation_m) return reject("translation_jump");
  if (rotationAngleDeg(estimate.T_current_previous.rotation()) > config_.max_rotation_deg) return reject("rotation_jump");
  return true;
}

void PoseAccumulator::reset() { T_world_camera_ = Eigen::Isometry3d::Identity(); }

Eigen::Isometry3d PoseAccumulator::accumulate(const Eigen::Isometry3d& T_current_previous) {
  T_world_camera_ = T_world_camera_ * T_current_previous.inverse();
  return T_world_camera_;
}

VoStateMachine::VoStateMachine(int max_consecutive_failures)
    : max_consecutive_failures_(std::max(1, max_consecutive_failures)) {}

TrackingState VoStateMachine::initialize() {
  state_ = TrackingState::TRACKING;
  consecutive_failures_ = 0;
  return state_;
}

TrackingState VoStateMachine::update(bool valid_motion, bool degraded) {
  if (valid_motion) {
    consecutive_failures_ = 0;
    state_ = degraded ? TrackingState::DEGRADED : TrackingState::TRACKING;
  } else {
    ++consecutive_failures_;
    state_ = consecutive_failures_ >= max_consecutive_failures_ ? TrackingState::LOST : TrackingState::DEGRADED;
    if (state_ == TrackingState::LOST && consecutive_failures_ == max_consecutive_failures_) ++reinitializations_;
  }
  return state_;
}

Eigen::Quaterniond TrajectoryWriter::normalizedQuaternion(const Eigen::Matrix3d& rotation) {
  Eigen::Quaterniond quaternion(rotation);
  quaternion.normalize();
  if (quaternion.w() < 0.0) quaternion.coeffs() *= -1.0;
  return quaternion;
}

bool TrajectoryWriter::writeTum(const std::filesystem::path& path,
                                const std::vector<TrajectoryPose>& trajectory,
                                std::string* reason) {
  std::ofstream stream(path);
  if (!stream) {
    if (reason) *reason = "cannot_open_trajectory_output";
    return false;
  }
  stream << std::fixed << std::setprecision(9);
  double previous_timestamp = -std::numeric_limits<double>::infinity();
  for (const auto& pose : trajectory) {
    if (!(pose.timestamp > previous_timestamp) || !pose.T_world_camera.matrix().allFinite()) {
      if (reason) *reason = "invalid_or_duplicate_trajectory_pose";
      return false;
    }
    const auto quaternion = normalizedQuaternion(pose.T_world_camera.rotation());
    const auto& translation = pose.T_world_camera.translation();
    stream << pose.timestamp << ' ' << translation.x() << ' ' << translation.y() << ' '
           << translation.z() << ' ' << quaternion.x() << ' ' << quaternion.y() << ' '
           << quaternion.z() << ' ' << quaternion.w() << '\n';
    previous_timestamp = pose.timestamp;
  }
  return static_cast<bool>(stream);
}

TrajectoryEvaluation TrajectoryEvaluator::evaluate(
    const std::vector<TrajectoryPose>& estimated,
    const std::vector<TrajectoryPose>& groundtruth, std::size_t rpe_delta) {
  TrajectoryEvaluation result;
  if (estimated.size() != groundtruth.size() || estimated.size() < 3) {
    result.failure_reason = "trajectory_size_mismatch_or_too_short";
    return result;
  }
  if (rpe_delta == 0 || rpe_delta >= estimated.size()) {
    result.failure_reason = "invalid_rpe_delta";
    return result;
  }
  Eigen::Vector3d estimated_center = Eigen::Vector3d::Zero();
  Eigen::Vector3d groundtruth_center = Eigen::Vector3d::Zero();
  for (std::size_t i = 0; i < estimated.size(); ++i) {
    estimated_center += estimated[i].T_world_camera.translation();
    groundtruth_center += groundtruth[i].T_world_camera.translation();
  }
  estimated_center /= static_cast<double>(estimated.size());
  groundtruth_center /= static_cast<double>(groundtruth.size());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (std::size_t i = 0; i < estimated.size(); ++i) {
    covariance += (estimated[i].T_world_camera.translation() - estimated_center) *
                  (groundtruth[i].T_world_camera.translation() - groundtruth_center).transpose();
  }
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d correction = Eigen::Matrix3d::Identity();
  if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0) correction(2, 2) = -1.0;
  const Eigen::Matrix3d alignment_rotation = svd.matrixV() * correction * svd.matrixU().transpose();
  const Eigen::Vector3d alignment_translation = groundtruth_center - alignment_rotation * estimated_center;
  std::vector<Eigen::Isometry3d> aligned;
  std::vector<double> ate;
  aligned.reserve(estimated.size());
  for (std::size_t i = 0; i < estimated.size(); ++i) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = alignment_rotation * estimated[i].T_world_camera.rotation();
    pose.translation() = alignment_rotation * estimated[i].T_world_camera.translation() + alignment_translation;
    aligned.push_back(pose);
    ate.push_back((pose.translation() - groundtruth[i].T_world_camera.translation()).norm());
  }
  double ate_squared_sum = 0.0;
  for (double error : ate) ate_squared_sum += error * error;
  result.ate_rmse_m = std::sqrt(ate_squared_sum / static_cast<double>(ate.size()));
  result.ate_median_m = percentile(ate, 0.5);
  double rpe_translation_squared_sum = 0.0;
  double rpe_rotation_squared_sum = 0.0;
  for (std::size_t i = 0; i + rpe_delta < aligned.size(); ++i) {
    const std::size_t j = i + rpe_delta;
    const Eigen::Isometry3d groundtruth_relative = groundtruth[i].T_world_camera.inverse() * groundtruth[j].T_world_camera;
    const Eigen::Isometry3d estimated_relative = aligned[i].inverse() * aligned[j];
    const Eigen::Isometry3d error = groundtruth_relative.inverse() * estimated_relative;
    rpe_translation_squared_sum += error.translation().squaredNorm();
    const double rotation_error = MotionValidator::rotationAngleDeg(error.rotation());
    rpe_rotation_squared_sum += rotation_error * rotation_error;
    ++result.rpe_pair_count;
  }
  result.rpe_translation_rmse_m = std::sqrt(rpe_translation_squared_sum / result.rpe_pair_count);
  result.rpe_rotation_rmse_deg = std::sqrt(rpe_rotation_squared_sum / result.rpe_pair_count);
  result.pose_count = estimated.size();
  result.alignment_scale = 1.0;
  result.success = true;
  return result;
}

bool writeFrameMetricsCsv(const std::filesystem::path& path,
                          const std::vector<VoFrameMetrics>& metrics) {
  std::ofstream stream(path);
  if (!stream) return false;
  stream << "frame_index,timestamp,keypoints_previous,keypoints_current,raw_matches,ratio_matches,mutual_matches,"
            "valid_depth_correspondences,pnp_inliers,inlier_ratio,reprojection_rmse_px,translation_norm_m,"
            "rotation_angle_deg,extraction_latency_ms,matching_latency_ms,depth_build_latency_ms,pnp_latency_ms,"
            "total_latency_ms,tracking_state,failure_reason\n";
  stream << std::setprecision(12);
  for (const auto& m : metrics) {
    stream << m.frame_index << ',' << m.timestamp << ',' << m.keypoints_previous << ',' << m.keypoints_current
           << ',' << m.raw_matches << ',' << m.ratio_matches << ',' << m.mutual_matches << ','
           << m.valid_depth_correspondences << ',' << m.pnp_inliers << ',' << m.inlier_ratio << ',';
    if (std::isfinite(m.reprojection_rmse_px)) stream << m.reprojection_rmse_px;
    stream << ',' << m.translation_norm_m << ',' << m.rotation_angle_deg << ',' << m.extraction_latency_ms
           << ',' << m.matching_latency_ms << ',' << m.depth_build_latency_ms << ',' << m.pnp_latency_ms
           << ',' << m.total_latency_ms << ',' << toString(m.tracking_state) << ',' << csvSafe(m.failure_reason) << '\n';
  }
  return static_cast<bool>(stream);
}

bool writeFailureEventsCsv(const std::filesystem::path& path,
                           const std::vector<VoFrameMetrics>& metrics) {
  std::ofstream stream(path);
  if (!stream) return false;
  stream << "frame_index,timestamp,keypoints_current,mutual_matches,valid_depth_correspondences,pnp_inliers,"
            "inlier_ratio,reprojection_rmse_px,translation_norm_m,rotation_angle_deg,tracking_state,failure_reason\n";
  stream << std::setprecision(12);
  for (const auto& m : metrics) {
    if (m.failure_reason.empty()) continue;
    stream << m.frame_index << ',' << m.timestamp << ',' << m.keypoints_current << ',' << m.mutual_matches
           << ',' << m.valid_depth_correspondences << ',' << m.pnp_inliers << ',' << m.inlier_ratio << ',';
    if (std::isfinite(m.reprojection_rmse_px)) stream << m.reprojection_rmse_px;
    stream << ',' << m.translation_norm_m << ',' << m.rotation_angle_deg << ',' << toString(m.tracking_state)
           << ',' << csvSafe(m.failure_reason) << '\n';
  }
  return static_cast<bool>(stream);
}

}  // namespace rgbd_vo_core
