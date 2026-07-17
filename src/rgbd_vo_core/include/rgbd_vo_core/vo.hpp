#pragma once

#include <cstddef>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include "rgbd_perception_core/core.hpp"

namespace rgbd_vo_core {

using CameraModel = rgbd_perception_core::CameraModel;

enum class TrackingState { UNINITIALIZED, TRACKING, DEGRADED, LOST };
std::string toString(TrackingState state);

struct TimedPath {
  double timestamp{0.0};
  std::filesystem::path path;
};

struct AssociatedFrame {
  TimedPath rgb;
  TimedPath depth;
  double time_difference{0.0};
};

struct FrameData {
  double timestamp{0.0};
  cv::Mat color;
  cv::Mat depth;
  CameraModel camera;
  std::size_t frame_index{0};
};

struct FeatureFrame {
  double timestamp{0.0};
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;
  std::vector<unsigned char> valid_depth_mask;
};

struct MatchResult {
  int raw_match_count{0};
  int ratio_test_match_count{0};
  int mutual_match_count{0};
  int valid_depth_correspondence_count{0};
  int depth_filtered_count{0};
  std::vector<cv::DMatch> matches;
  std::vector<cv::Point3f> points_previous_3d;
  std::vector<cv::Point2f> points_current_2d;
};

struct ReprojectionStatistics {
  double rmse{std::numeric_limits<double>::quiet_NaN()};
  double median{std::numeric_limits<double>::quiet_NaN()};
  double p95{std::numeric_limits<double>::quiet_NaN()};
};

// Transform convention: T_a_b maps coordinates expressed in frame b into frame a.
struct PoseEstimate {
  bool success{false};
  Eigen::Isometry3d T_current_previous{Eigen::Isometry3d::Identity()};
  std::vector<int> inlier_indices;
  int inlier_count{0};
  double inlier_ratio{0.0};
  ReprojectionStatistics reprojection;
  std::string failure_reason;
};

struct TrajectoryPose {
  double timestamp{0.0};
  Eigen::Isometry3d T_world_camera{Eigen::Isometry3d::Identity()};
  TrackingState state{TrackingState::UNINITIALIZED};
  std::size_t segment_id{0};
};

struct TrajectoryEvaluation {
  bool success{false};
  std::size_t pose_count{0};
  std::size_t rpe_pair_count{0};
  double alignment_scale{1.0};
  double ate_rmse_m{std::numeric_limits<double>::quiet_NaN()};
  double ate_median_m{std::numeric_limits<double>::quiet_NaN()};
  double rpe_translation_rmse_m{std::numeric_limits<double>::quiet_NaN()};
  double rpe_rotation_rmse_deg{std::numeric_limits<double>::quiet_NaN()};
  std::string failure_reason;
};

struct OrbConfig {
  int nfeatures{2000};
  float scale_factor{1.2F};
  int nlevels{8};
  int edge_threshold{31};
  int first_level{0};
  int wta_k{2};
  int score_type{cv::ORB::HARRIS_SCORE};
  int patch_size{31};
  int fast_threshold{20};
  bool use_clahe{false};
  double clahe_clip_limit{2.0};
};

struct MatcherConfig {
  float ratio_threshold{0.75F};
  bool use_mutual_check{true};
  int max_hamming_distance{64};
  int min_raw_matches{20};
  int min_valid_correspondences{15};
};

struct DepthConfig {
  double depth_scale{1.0 / 5000.0};
  double min_depth{0.2};
  double max_depth{5.0};
};

struct PnPConfig {
  int min_correspondences{15};
  int min_inliers{12};
  double min_inlier_ratio{0.25};
  int ransac_iterations{200};
  float reprojection_error_px{3.0F};
  double confidence{0.999};
  // OpenCV SolvePnPMethod value 1 is SOLVEPNP_EPNP.
  int pnp_method{1};
  bool enable_refine_lm{true};
  unsigned int random_seed{7};
};

struct MotionConfig {
  int min_inliers{12};
  double min_inlier_ratio{0.25};
  double max_reprojection_rmse_px{3.0};
  double max_translation_m{0.25};
  double max_rotation_deg{25.0};
  double rotation_orthogonality_tolerance{1e-5};
  double determinant_tolerance{1e-5};
};

struct VoFrameMetrics {
  std::size_t frame_index{0};
  double timestamp{0.0};
  int keypoints_previous{0};
  int keypoints_current{0};
  int raw_matches{0};
  int ratio_matches{0};
  int mutual_matches{0};
  int valid_depth_correspondences{0};
  int pnp_inliers{0};
  double inlier_ratio{0.0};
  double reprojection_rmse_px{std::numeric_limits<double>::quiet_NaN()};
  double translation_norm_m{0.0};
  double rotation_angle_deg{0.0};
  double extraction_latency_ms{0.0};
  double matching_latency_ms{0.0};
  double depth_build_latency_ms{0.0};
  double pnp_latency_ms{0.0};
  double total_latency_ms{0.0};
  TrackingState tracking_state{TrackingState::UNINITIALIZED};
  std::string failure_reason;
};

class TumDatasetReader {
 public:
  explicit TumDatasetReader(std::filesystem::path dataset_root);
  std::vector<TimedPath> readList(const std::string& filename) const;
  bool validate(std::string* reason = nullptr) const;
  const std::filesystem::path& root() const { return root_; }
 private:
  std::filesystem::path root_;
};

class TimestampAssociator {
 public:
  explicit TimestampAssociator(double max_difference_seconds = 0.02);
  std::vector<AssociatedFrame> associate(const std::vector<TimedPath>& rgb,
                                         const std::vector<TimedPath>& depth) const;
  double maxDifference() const { return max_difference_seconds_; }
 private:
  double max_difference_seconds_;
};

class OrbFeatureExtractor {
 public:
  explicit OrbFeatureExtractor(OrbConfig config = {});
  FeatureFrame extract(const FrameData& frame) const;
  cv::Mat drawKeypoints(const cv::Mat& color, const FeatureFrame& features) const;
 private:
  OrbConfig config_;
  cv::Ptr<cv::ORB> orb_;
};

class FeatureMatcher {
 public:
  explicit FeatureMatcher(MatcherConfig config = {});
  MatchResult match(const FeatureFrame& previous, const FeatureFrame& current) const;
  static std::vector<cv::DMatch> ratioFilter(
      const std::vector<std::vector<cv::DMatch>>& knn, float ratio, int max_distance);
  static std::vector<cv::DMatch> mutualFilter(const std::vector<cv::DMatch>& forward,
                                               const std::vector<cv::DMatch>& reverse);
  static std::vector<cv::DMatch> removeDuplicates(const std::vector<cv::DMatch>& matches);
 private:
  MatcherConfig config_;
};

class DepthCorrespondenceBuilder {
 public:
  explicit DepthCorrespondenceBuilder(DepthConfig config = {});
  std::optional<double> sampleNearest(const cv::Mat& depth, const cv::Point2f& pixel) const;
  MatchResult build(const MatchResult& matched,
                    const FeatureFrame& previous,
                    const FeatureFrame& current,
                    const cv::Mat& previous_depth,
                    const CameraModel& camera) const;
 private:
  DepthConfig config_;
};

class PnPPoseEstimator {
 public:
  explicit PnPPoseEstimator(PnPConfig config = {});
  PoseEstimate estimate(const std::vector<cv::Point3f>& points_previous_3d,
                        const std::vector<cv::Point2f>& points_current_2d,
                        const CameraModel& camera) const;
  static ReprojectionStatistics reprojectionStatistics(
      const std::vector<cv::Point3f>& object_points,
      const std::vector<cv::Point2f>& image_points,
      const std::vector<int>& inliers,
      const cv::Mat& rvec, const cv::Mat& tvec, const cv::Mat& camera_matrix);
 private:
  PnPConfig config_;
};

class MotionValidator {
 public:
  explicit MotionValidator(MotionConfig config = {});
  bool validate(const PoseEstimate& estimate, std::string* reason = nullptr) const;
  static bool validRotation(const Eigen::Matrix3d& rotation,
                            double orthogonality_tolerance = 1e-5,
                            double determinant_tolerance = 1e-5);
  static double rotationAngleDeg(const Eigen::Matrix3d& rotation);
 private:
  MotionConfig config_;
};

class PoseAccumulator {
 public:
  void reset();
  const Eigen::Isometry3d& pose() const { return T_world_camera_; }
  // T_world_current = T_world_previous * inverse(T_current_previous).
  Eigen::Isometry3d accumulate(const Eigen::Isometry3d& T_current_previous);
 private:
  Eigen::Isometry3d T_world_camera_{Eigen::Isometry3d::Identity()};
};

class VoStateMachine {
 public:
  explicit VoStateMachine(int max_consecutive_failures = 3);
  TrackingState initialize();
  TrackingState update(bool valid_motion, bool degraded = false);
  TrackingState state() const { return state_; }
  int consecutiveFailures() const { return consecutive_failures_; }
  int reinitializations() const { return reinitializations_; }
 private:
  TrackingState state_{TrackingState::UNINITIALIZED};
  int consecutive_failures_{0};
  int max_consecutive_failures_{3};
  int reinitializations_{0};
};

class TrajectoryWriter {
 public:
  static bool writeTum(const std::filesystem::path& path,
                       const std::vector<TrajectoryPose>& trajectory,
                       std::string* reason = nullptr);
  static Eigen::Quaterniond normalizedQuaternion(const Eigen::Matrix3d& rotation);
};

class TrajectoryEvaluator {
 public:
  // Inputs must already be timestamp-associated. Alignment is rigid SE(3); scale is always 1.
  static TrajectoryEvaluation evaluate(const std::vector<TrajectoryPose>& estimated,
                                       const std::vector<TrajectoryPose>& groundtruth,
                                       std::size_t rpe_delta = 1);
};

bool writeFrameMetricsCsv(const std::filesystem::path& path,
                          const std::vector<VoFrameMetrics>& metrics);
bool writeFailureEventsCsv(const std::filesystem::path& path,
                           const std::vector<VoFrameMetrics>& metrics);

}  // namespace rgbd_vo_core
