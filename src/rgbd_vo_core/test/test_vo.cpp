#include "rgbd_vo_core/vo.hpp"

#include <filesystem>
#include <fstream>
#include <limits>
#include <numeric>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

namespace {

rgbd_vo_core::CameraModel camera() {
  return {500.0, 500.0, 320.0, 240.0, 640, 480};
}

std::filesystem::path temporaryDirectory(const std::string& name) {
  const auto path = std::filesystem::temp_directory_path() / ("rgbd_vo_" + name);
  std::filesystem::create_directories(path);
  return path;
}

std::pair<std::vector<cv::Point3f>, std::vector<cv::Point2f>> syntheticCorrespondences(
    const cv::Mat& rvec, const cv::Mat& tvec) {
  std::vector<cv::Point3f> points;
  for (int y = -2; y <= 2; ++y) {
    for (int x = -3; x <= 3; ++x) {
      points.emplace_back(0.12F * x, 0.10F * y, 1.5F + 0.03F * (x + y + 5));
    }
  }
  std::vector<cv::Point2f> image;
  const auto c = camera();
  const cv::Mat K = (cv::Mat_<double>(3, 3) << c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1);
  cv::projectPoints(points, rvec, tvec, K, cv::noArray(), image);
  return {points, image};
}

}  // namespace

TEST(TumDatasetReader, ParsesCommentsAndSorts) {
  const auto dir = temporaryDirectory("reader");
  std::filesystem::create_directories(dir / "rgb");
  { std::ofstream(dir / "rgb.txt") << "# comment\n2.0 rgb/b.png\n1.0 rgb/a.png\n"; }
  { std::ofstream(dir / "depth.txt") << "1.0 rgb/a.png\n"; }
  { std::ofstream(dir / "rgb/a.png") << "x"; }
  rgbd_vo_core::TumDatasetReader reader(dir);
  const auto entries = reader.readList("rgb.txt");
  ASSERT_EQ(entries.size(), 2U);
  EXPECT_DOUBLE_EQ(entries.front().timestamp, 1.0);
  std::string reason;
  EXPECT_TRUE(reader.validate(&reason)) << reason;
}

TEST(TimestampAssociator, FindsNearestUniquePairs) {
  std::vector<rgbd_vo_core::TimedPath> rgb{{1.00, "a"}, {1.03, "b"}};
  std::vector<rgbd_vo_core::TimedPath> depth{{1.01, "c"}, {1.031, "d"}};
  const auto pairs = rgbd_vo_core::TimestampAssociator(0.02).associate(rgb, depth);
  ASSERT_EQ(pairs.size(), 2U);
  EXPECT_NEAR(pairs[0].time_difference, 0.01, 1e-12);
  EXPECT_NEAR(pairs[1].time_difference, 0.001, 1e-12);
}

TEST(TimestampAssociator, EnforcesMaximumDifference) {
  const auto pairs = rgbd_vo_core::TimestampAssociator(0.01).associate({{1.0, "a"}}, {{1.02, "b"}});
  EXPECT_TRUE(pairs.empty());
}

TEST(OrbFeatureExtractor, HandlesEmptyImage) {
  rgbd_vo_core::OrbFeatureExtractor extractor;
  rgbd_vo_core::FrameData frame;
  EXPECT_TRUE(extractor.extract(frame).descriptors.empty());
}

TEST(FeatureMatcher, RatioTest) {
  std::vector<std::vector<cv::DMatch>> knn{
    {cv::DMatch(0, 0, 10.0F), cv::DMatch(0, 1, 20.0F)},
    {cv::DMatch(1, 1, 18.0F), cv::DMatch(1, 2, 20.0F)}};
  const auto output = rgbd_vo_core::FeatureMatcher::ratioFilter(knn, 0.75F, 64);
  ASSERT_EQ(output.size(), 1U);
  EXPECT_EQ(output.front().queryIdx, 0);
}

TEST(FeatureMatcher, MutualCheck) {
  std::vector<cv::DMatch> forward{cv::DMatch(0, 2, 10.0F), cv::DMatch(1, 3, 11.0F)};
  std::vector<cv::DMatch> reverse{cv::DMatch(2, 0, 9.0F), cv::DMatch(3, 4, 9.0F)};
  const auto output = rgbd_vo_core::FeatureMatcher::mutualFilter(forward, reverse);
  ASSERT_EQ(output.size(), 1U);
  EXPECT_EQ(output.front().trainIdx, 2);
}

TEST(FeatureMatcher, RemovesDuplicateIndicesUsingBestDistance) {
  std::vector<cv::DMatch> input{cv::DMatch(0, 1, 20.0F), cv::DMatch(0, 2, 10.0F),
                                cv::DMatch(3, 2, 5.0F)};
  const auto output = rgbd_vo_core::FeatureMatcher::removeDuplicates(input);
  ASSERT_EQ(output.size(), 2U);
  EXPECT_EQ(output.front().queryIdx, 3);
}

TEST(DepthCorrespondenceBuilder, RejectsInvalidDepthValues) {
  rgbd_vo_core::DepthCorrespondenceBuilder builder({0.001, 0.2, 5.0});
  cv::Mat depth(2, 3, CV_32FC1);
  depth.at<float>(0, 0) = 0.0F;
  depth.at<float>(0, 1) = std::numeric_limits<float>::quiet_NaN();
  depth.at<float>(0, 2) = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(builder.sampleNearest(depth, {0, 0}));
  EXPECT_FALSE(builder.sampleNearest(depth, {1, 0}));
  EXPECT_FALSE(builder.sampleNearest(depth, {2, 0}));
}

TEST(DepthCorrespondenceBuilder, NearestNeighborSampling) {
  rgbd_vo_core::DepthCorrespondenceBuilder builder({0.001, 0.2, 5.0});
  cv::Mat depth = cv::Mat::zeros(3, 3, CV_16UC1);
  depth.at<std::uint16_t>(1, 2) = 1500;
  const auto sampled = builder.sampleNearest(depth, {1.6F, 1.2F});
  ASSERT_TRUE(sampled);
  EXPECT_NEAR(*sampled, 1.5, 1e-12);
}

TEST(DepthCorrespondenceBuilder, PreservesThreeDTwoDIndexAlignment) {
  rgbd_vo_core::DepthCorrespondenceBuilder builder({0.001, 0.2, 5.0});
  rgbd_vo_core::FeatureFrame previous, current;
  previous.keypoints.emplace_back(cv::Point2f(320, 240), 1.0F);
  previous.keypoints.emplace_back(cv::Point2f(321, 240), 1.0F);
  current.keypoints.emplace_back(cv::Point2f(322, 240), 1.0F);
  current.keypoints.emplace_back(cv::Point2f(323, 240), 1.0F);
  rgbd_vo_core::MatchResult matches;
  matches.matches = {cv::DMatch(0, 0, 1), cv::DMatch(1, 1, 1)};
  cv::Mat depth = cv::Mat::zeros(480, 640, CV_16UC1);
  depth.at<std::uint16_t>(240, 320) = 1000;
  depth.at<std::uint16_t>(240, 321) = 2000;
  const auto output = builder.build(matches, previous, current, depth, camera());
  ASSERT_EQ(output.points_previous_3d.size(), output.points_current_2d.size());
  ASSERT_EQ(output.points_previous_3d.size(), 2U);
  EXPECT_FLOAT_EQ(output.points_current_2d[1].x, 323.0F);
  EXPECT_FLOAT_EQ(output.points_previous_3d[1].z, 2.0F);
}

TEST(PnPPoseEstimator, RecoversKnownCurrentPreviousTransform) {
  const cv::Mat rvec = (cv::Mat_<double>(3, 1) << 0.01, -0.02, 0.015);
  const cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.04, -0.01, 0.02);
  const auto data = syntheticCorrespondences(rvec, tvec);
  rgbd_vo_core::PnPConfig config;
  config.min_correspondences = 8;
  config.min_inliers = 8;
  config.min_inlier_ratio = 0.5;
  const auto estimate = rgbd_vo_core::PnPPoseEstimator(config).estimate(data.first, data.second, camera());
  ASSERT_TRUE(estimate.success) << estimate.failure_reason;
  EXPECT_NEAR(estimate.T_current_previous.translation().x(), 0.04, 1e-4);
  EXPECT_NEAR(estimate.T_current_previous.translation().y(), -0.01, 1e-4);
  EXPECT_NEAR(estimate.T_current_previous.translation().z(), 0.02, 1e-4);
}

TEST(PnPPoseEstimator, RejectsInsufficientCorrespondences) {
  rgbd_vo_core::PnPConfig config;
  config.min_correspondences = 6;
  const auto estimate = rgbd_vo_core::PnPPoseEstimator(config).estimate(
      std::vector<cv::Point3f>(4), std::vector<cv::Point2f>(4), camera());
  EXPECT_FALSE(estimate.success);
  EXPECT_EQ(estimate.failure_reason, "insufficient_correspondences");
}

TEST(PnPPoseEstimator, ComputesZeroReprojectionError) {
  const cv::Mat rvec = cv::Mat::zeros(3, 1, CV_64F);
  const cv::Mat tvec = cv::Mat::zeros(3, 1, CV_64F);
  const auto data = syntheticCorrespondences(rvec, tvec);
  std::vector<int> indices(data.first.size());
  std::iota(indices.begin(), indices.end(), 0);
  const auto c = camera();
  const cv::Mat K = (cv::Mat_<double>(3, 3) << c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1);
  const auto statistics = rgbd_vo_core::PnPPoseEstimator::reprojectionStatistics(
      data.first, data.second, indices, rvec, tvec, K);
  EXPECT_LT(statistics.rmse, 1e-5);
}

TEST(MotionValidator, ChecksRotationMatrix) {
  EXPECT_TRUE(rgbd_vo_core::MotionValidator::validRotation(Eigen::Matrix3d::Identity()));
  Eigen::Matrix3d invalid = Eigen::Matrix3d::Identity();
  invalid(0, 0) = 2.0;
  EXPECT_FALSE(rgbd_vo_core::MotionValidator::validRotation(invalid));
}

TEST(MotionValidator, RejectsTranslationThreshold) {
  rgbd_vo_core::PoseEstimate estimate;
  estimate.success = true;
  estimate.inlier_count = 20;
  estimate.inlier_ratio = 0.8;
  estimate.reprojection.rmse = 1.0;
  estimate.T_current_previous.translation().x() = 1.0;
  rgbd_vo_core::MotionConfig config;
  config.max_translation_m = 0.2;
  std::string reason;
  EXPECT_FALSE(rgbd_vo_core::MotionValidator(config).validate(estimate, &reason));
  EXPECT_EQ(reason, "translation_jump");
}

TEST(PoseConvention, PnPDirectionIsPreviousToCurrent) {
  Eigen::Isometry3d T_current_previous = Eigen::Isometry3d::Identity();
  T_current_previous.translation().x() = 0.1;
  const Eigen::Vector3d point_previous(0.2, 0.0, 1.0);
  const Eigen::Vector3d point_current = T_current_previous * point_previous;
  EXPECT_NEAR(point_current.x(), 0.3, 1e-12);
}

TEST(PoseAccumulator, UsesInverseCurrentPrevious) {
  rgbd_vo_core::PoseAccumulator accumulator;
  Eigen::Isometry3d T_current_previous = Eigen::Isometry3d::Identity();
  T_current_previous.translation().x() = 0.1;
  const auto T_world_current = accumulator.accumulate(T_current_previous);
  EXPECT_NEAR(T_world_current.translation().x(), -0.1, 1e-12);
  EXPECT_NEAR((T_world_current * T_current_previous).matrix().norm(),
              Eigen::Isometry3d::Identity().matrix().norm(), 1e-12);
}

TEST(TrajectoryWriter, NormalizesQuaternion) {
  Eigen::Matrix3d rotation = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()).toRotationMatrix();
  EXPECT_NEAR(rgbd_vo_core::TrajectoryWriter::normalizedQuaternion(rotation).norm(), 1.0, 1e-12);
}

TEST(TrajectoryWriter, WritesTumAndRejectsDuplicateTimestamp) {
  const auto dir = temporaryDirectory("trajectory");
  std::vector<rgbd_vo_core::TrajectoryPose> trajectory{{1.0, Eigen::Isometry3d::Identity(),
      rgbd_vo_core::TrackingState::TRACKING, 0}};
  std::string reason;
  EXPECT_TRUE(rgbd_vo_core::TrajectoryWriter::writeTum(dir / "ok.txt", trajectory, &reason));
  trajectory.push_back(trajectory.front());
  EXPECT_FALSE(rgbd_vo_core::TrajectoryWriter::writeTum(dir / "bad.txt", trajectory, &reason));
}

TEST(VoStateMachine, TransitionsToLostAndRecoversWithoutCountingLostAsTracking) {
  rgbd_vo_core::VoStateMachine state(2);
  EXPECT_EQ(state.initialize(), rgbd_vo_core::TrackingState::TRACKING);
  EXPECT_EQ(state.update(false), rgbd_vo_core::TrackingState::DEGRADED);
  EXPECT_EQ(state.update(false), rgbd_vo_core::TrackingState::LOST);
  EXPECT_EQ(state.reinitializations(), 1);
  EXPECT_EQ(state.update(true), rgbd_vo_core::TrackingState::TRACKING);
}

TEST(TrajectoryEvaluator, IdenticalTrajectoryHasZeroAte) {
  std::vector<rgbd_vo_core::TrajectoryPose> trajectory;
  for (int index = 0; index < 5; ++index) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation().x() = 0.1 * index;
    trajectory.push_back({static_cast<double>(index), pose, rgbd_vo_core::TrackingState::TRACKING, 0});
  }
  const auto result = rgbd_vo_core::TrajectoryEvaluator::evaluate(trajectory, trajectory, 1);
  ASSERT_TRUE(result.success);
  EXPECT_LT(result.ate_rmse_m, 1e-12);
  EXPECT_EQ(result.alignment_scale, 1.0);
}

TEST(TrajectoryEvaluator, RigidTransformIsRemovedButScaleErrorRemains) {
  std::vector<rgbd_vo_core::TrajectoryPose> groundtruth, estimated;
  const Eigen::Matrix3d rotation = Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  for (int index = 0; index < 6; ++index) {
    Eigen::Isometry3d gt = Eigen::Isometry3d::Identity();
    gt.translation() = Eigen::Vector3d(0.1 * index, 0.03 * index * index, 0.0);
    Eigen::Isometry3d est = Eigen::Isometry3d::Identity();
    est.linear() = rotation;
    est.translation() = rotation * (2.0 * gt.translation()) + Eigen::Vector3d(1, 2, 3);
    groundtruth.push_back({static_cast<double>(index), gt, rgbd_vo_core::TrackingState::TRACKING, 0});
    estimated.push_back({static_cast<double>(index), est, rgbd_vo_core::TrackingState::TRACKING, 0});
  }
  const auto result = rgbd_vo_core::TrajectoryEvaluator::evaluate(estimated, groundtruth, 1);
  ASSERT_TRUE(result.success);
  EXPECT_GT(result.ate_rmse_m, 0.1);
  EXPECT_EQ(result.alignment_scale, 1.0);
}

TEST(TrajectoryEvaluator, KnownRelativeRotationProducesRpe) {
  std::vector<rgbd_vo_core::TrajectoryPose> groundtruth, estimated;
  for (int index = 0; index < 5; ++index) {
    Eigen::Isometry3d gt = Eigen::Isometry3d::Identity();
    gt.translation().x() = 0.1 * index;
    Eigen::Isometry3d est = gt;
    est.linear() = Eigen::AngleAxisd(index * 0.1, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    groundtruth.push_back({static_cast<double>(index), gt, rgbd_vo_core::TrackingState::TRACKING, 0});
    estimated.push_back({static_cast<double>(index), est, rgbd_vo_core::TrackingState::TRACKING, 0});
  }
  const auto result = rgbd_vo_core::TrajectoryEvaluator::evaluate(estimated, groundtruth, 1);
  ASSERT_TRUE(result.success);
  EXPECT_NEAR(result.rpe_rotation_rmse_deg, 0.1 * 180.0 / std::acos(-1.0), 1e-6);
}
