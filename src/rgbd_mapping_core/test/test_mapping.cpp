#include "rgbd_mapping_core/mapping.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>

#include <gtest/gtest.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

namespace {

rgbd_mapping_core::CameraModel camera() { return {100.0, 100.0, 1.0, 1.0, 3, 3}; }

rgbd_mapping_core::PointT point(float x, float y, float z,
                                std::uint8_t r = 10, std::uint8_t g = 20, std::uint8_t b = 30) {
  rgbd_mapping_core::PointT p; p.x = x; p.y = y; p.z = z; p.r = r; p.g = g; p.b = b; return p;
}

rgbd_mapping_core::Cloud::Ptr cloud(std::initializer_list<rgbd_mapping_core::PointT> points) {
  auto output = rgbd_mapping_core::Cloud::Ptr(new rgbd_mapping_core::Cloud);
  for (const auto& p : points) output->push_back(p);
  return output;
}

std::filesystem::path temporary(const std::string& name) {
  const auto path = std::filesystem::temp_directory_path() / ("mapping_" + name);
  std::filesystem::create_directories(path);
  return path;
}

rgbd_mapping_core::MappingPose pose(std::size_t index, double x = 0.0, double angle = 0.0) {
  rgbd_mapping_core::MappingPose p; p.frame_index = index; p.timestamp = index;
  p.T_world_camera.translation().x() = x;
  p.T_world_camera.linear() = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return p;
}

}  // namespace

TEST(RgbdCloudBuilder, BackProjectsKnownPixelDepth) {
  rgbd_mapping_core::MappingConfig config; config.depth_scale = 0.001; config.min_depth_m = 0.1;
  cv::Mat color = cv::Mat::zeros(3, 3, CV_8UC3), depth = cv::Mat::zeros(3, 3, CV_16UC1);
  depth.at<std::uint16_t>(1, 2) = 1000;
  const auto p = rgbd_mapping_core::RgbdCloudBuilder(camera(), config).backProject(color, depth, 2, 1);
  ASSERT_TRUE(p); EXPECT_NEAR(p->x, 0.01, 1e-6); EXPECT_NEAR(p->y, 0.0, 1e-6); EXPECT_FLOAT_EQ(p->z, 1.0F);
}

TEST(RgbdCloudBuilder, PreservesBgrAsRgbFields) {
  rgbd_mapping_core::MappingConfig config; config.depth_scale = 0.001; config.min_depth_m = 0.1;
  cv::Mat color = cv::Mat::zeros(3, 3, CV_8UC3), depth = cv::Mat::ones(3, 3, CV_16UC1) * 1000;
  color.at<cv::Vec3b>(1, 1) = {7, 8, 9};
  const auto p = rgbd_mapping_core::RgbdCloudBuilder(camera(), config).backProject(color, depth, 1, 1);
  ASSERT_TRUE(p); EXPECT_EQ(p->r, 9); EXPECT_EQ(p->g, 8); EXPECT_EQ(p->b, 7);
}

TEST(RgbdCloudBuilder, FiltersInvalidDepth) {
  rgbd_mapping_core::MappingConfig config; config.depth_scale = 1.0; config.min_depth_m = 0.1;
  cv::Mat color = cv::Mat::zeros(3, 3, CV_8UC3), depth(3, 3, CV_32FC1, cv::Scalar(1.0));
  depth.at<float>(0, 0) = 0; depth.at<float>(0, 1) = std::numeric_limits<float>::quiet_NaN();
  auto builder = rgbd_mapping_core::RgbdCloudBuilder(camera(), config);
  EXPECT_FALSE(builder.backProject(color, depth, 0, 0)); EXPECT_FALSE(builder.backProject(color, depth, 1, 0));
}

TEST(PointTransform, Identity) {
  auto input = cloud({point(1, 2, 3)});
  const auto output = rgbd_mapping_core::MapFusionPipeline::transformCloud(input, Eigen::Isometry3d::Identity());
  ASSERT_EQ(output->size(), 1U); EXPECT_FLOAT_EQ(output->front().x, 1);
}

TEST(PointTransform, PureTranslation) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity(); transform.translation() = Eigen::Vector3d(1, -2, 3);
  const auto output = rgbd_mapping_core::MapFusionPipeline::transformCloud(cloud({point(0, 0, 1)}), transform);
  EXPECT_NEAR(output->front().x, 1, 1e-6); EXPECT_NEAR(output->front().y, -2, 1e-6); EXPECT_NEAR(output->front().z, 4, 1e-6);
}

TEST(PointTransform, PureRotation) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = Eigen::AngleAxisd(std::acos(-1.0)/2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto output = rgbd_mapping_core::MapFusionPipeline::transformCloud(cloud({point(1, 0, 0)}), transform);
  EXPECT_NEAR(output->front().x, 0, 1e-6); EXPECT_NEAR(output->front().y, 1, 1e-6);
}

TEST(PointTransform, RotationTranslationAndDirection) {
  Eigen::Isometry3d T_world_camera = Eigen::Isometry3d::Identity();
  T_world_camera.linear() = Eigen::AngleAxisd(std::acos(-1.0)/2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_world_camera.translation() = Eigen::Vector3d(2, 3, 4);
  const auto output = rgbd_mapping_core::MapFusionPipeline::transformCloud(cloud({point(1, 0, 0)}), T_world_camera);
  EXPECT_NEAR(output->front().x, 2, 1e-6); EXPECT_NEAR(output->front().y, 4, 1e-6); EXPECT_NEAR(output->front().z, 4, 1e-6);
}

TEST(PointTransform, MatchesPclTransformPointCloud) {
  auto input = cloud({point(-1, 2, 0.5)});
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity(); transform.translation() = Eigen::Vector3d(0.2, 0.3, -0.1);
  rgbd_mapping_core::Cloud expected; pcl::transformPointCloud(*input, expected, transform.matrix().cast<float>());
  const auto actual = rgbd_mapping_core::MapFusionPipeline::transformCloud(input, transform);
  EXPECT_NEAR(actual->front().x, expected.front().x, 1e-7);
  EXPECT_NEAR(actual->front().y, expected.front().y, 1e-7);
}

TEST(VoxelKey, NegativeCoordinatesUseFloorNotTruncation) {
  rgbd_mapping_core::IncrementalVoxelMap map(0.1, 10);
  const auto key = map.keyForPoint(point(-0.01F, -0.11F, 0.0F));
  ASSERT_TRUE(key); EXPECT_EQ(key->ix, -1); EXPECT_EQ(key->iy, -2); EXPECT_NE(key->ix, static_cast<int>(-0.01/0.1));
}

TEST(VoxelKey, HashIsStableAndEqualKeysMatch) {
  rgbd_mapping_core::VoxelKeyHash hash;
  const rgbd_mapping_core::VoxelKey a{-1, 2, 3}, b{-1, 2, 3}, c{-1, 2, 4};
  EXPECT_EQ(hash(a), hash(b)); EXPECT_FALSE(a == c); EXPECT_EQ(a, b);
}

TEST(VoxelAccumulator, SameVoxelAccumulatesCentroidColorAndCount) {
  rgbd_mapping_core::IncrementalVoxelMap map(1.0, 10);
  ASSERT_TRUE(map.integrate(cloud({point(0.1F,0.2F,0.3F,10,20,30), point(0.3F,0.4F,0.5F,30,40,50)}), 0).success);
  const auto output = map.toCloud(); ASSERT_EQ(output->size(), 1U);
  EXPECT_NEAR(output->front().x, 0.2, 1e-6); EXPECT_EQ(output->front().r, 20); EXPECT_EQ(map.sortedVoxels().front().second.observation_count, 2U);
}

TEST(VoxelAccumulator, DifferentVoxelsRemainSeparate) {
  rgbd_mapping_core::IncrementalVoxelMap map(0.1, 10);
  map.integrate(cloud({point(0,0,0), point(0.2F,0,0)}), 0); EXPECT_EQ(map.size(), 2U);
}

TEST(IncrementalVoxelMap, FiltersNonFinitePoints) {
  rgbd_mapping_core::IncrementalVoxelMap map(0.1, 10);
  auto invalid = point(0,0,0); invalid.x = std::numeric_limits<float>::quiet_NaN();
  map.integrate(cloud({invalid, point(0,0,0)}), 0); EXPECT_EQ(map.size(), 1U);
}

TEST(IncrementalVoxelMap, EnforcesMaximumVoxelLimitAtomically) {
  rgbd_mapping_core::IncrementalVoxelMap map(0.1, 1);
  const auto result = map.integrate(cloud({point(0,0,0), point(1,0,0)}), 0);
  EXPECT_FALSE(result.success); EXPECT_EQ(result.failure_reason, "maximum_voxel_limit_exceeded"); EXPECT_EQ(map.size(), 0U);
}

TEST(IncrementalVoxelMap, SortedOutputIsDeterministic) {
  rgbd_mapping_core::IncrementalVoxelMap first(0.1, 10), second(0.1, 10);
  first.integrate(cloud({point(1,0,0), point(-1,0,0), point(0,0,0)}), 0);
  second.integrate(cloud({point(0,0,0), point(1,0,0), point(-1,0,0)}), 0);
  const auto a = first.toCloud(), b = second.toCloud(); ASSERT_EQ(a->size(), b->size());
  for (std::size_t i=0;i<a->size();++i) EXPECT_FLOAT_EQ((*a)[i].x, (*b)[i].x);
}

TEST(MapSerializer, PcdSaveAndReadPreservesPoints) {
  const auto path = temporary("pcd") / "map.pcd"; std::string reason;
  ASSERT_TRUE(rgbd_mapping_core::MapSerializer::savePcdAscii(path, cloud({point(1,2,3,4,5,6)}), &reason)) << reason;
  const auto loaded = rgbd_mapping_core::MapSerializer::loadPcd(path, &reason); ASSERT_EQ(loaded->size(), 1U); EXPECT_EQ(loaded->front().r, 4);
}

TEST(MapSerializer, PlySaveAndReadPreservesPoints) {
  const auto path = temporary("ply") / "map.ply"; std::string reason;
  ASSERT_TRUE(rgbd_mapping_core::MapSerializer::savePlyAscii(path, cloud({point(1,2,3,4,5,6)}), &reason));
  rgbd_mapping_core::Cloud loaded; ASSERT_EQ(pcl::io::loadPLYFile(path.string(), loaded), 0); ASSERT_EQ(loaded.size(), 1U); EXPECT_EQ(loaded.front().g, 5);
}

TEST(MapSerializer, DeterministicPcdBytes) {
  const auto dir = temporary("deterministic"); auto map = cloud({point(-1,0,0),point(1,0,0)}); std::string reason;
  ASSERT_TRUE(rgbd_mapping_core::MapSerializer::savePcdAscii(dir/"a.pcd", map, &reason));
  ASSERT_TRUE(rgbd_mapping_core::MapSerializer::savePcdAscii(dir/"b.pcd", map, &reason));
  std::ifstream a(dir/"a.pcd",std::ios::binary), b(dir/"b.pcd",std::ios::binary);
  EXPECT_EQ(std::string(std::istreambuf_iterator<char>(a),{}), std::string(std::istreambuf_iterator<char>(b),{}));
}

TEST(KeyframeSelector, TranslationThreshold) {
  rgbd_mapping_core::MappingConfig config; config.keyframe_min_translation_m=0.1; config.keyframe_min_frame_gap=1;
  rgbd_mapping_core::MappingKeyframeSelector selector(config); EXPECT_TRUE(selector.evaluate(pose(0)).accepted);
  const auto decision=selector.evaluate(pose(1,0.11)); EXPECT_TRUE(decision.accepted); EXPECT_EQ(decision.reason,"translation_threshold");
}

TEST(KeyframeSelector, RotationThreshold) {
  rgbd_mapping_core::MappingConfig config; config.keyframe_min_rotation_deg=5; config.keyframe_min_frame_gap=1;
  rgbd_mapping_core::MappingKeyframeSelector selector(config); selector.evaluate(pose(0));
  const auto decision=selector.evaluate(pose(1,0,0.1)); EXPECT_TRUE(decision.accepted); EXPECT_EQ(decision.reason,"rotation_threshold");
}

TEST(KeyframeSelector, MaximumFrameGapForcesKeyframe) {
  rgbd_mapping_core::MappingConfig config; config.keyframe_max_frame_gap=4; config.keyframe_min_frame_gap=1;
  rgbd_mapping_core::MappingKeyframeSelector selector(config); selector.evaluate(pose(0));
  const auto decision=selector.evaluate(pose(4)); EXPECT_TRUE(decision.accepted); EXPECT_EQ(decision.reason,"max_frame_gap");
}

TEST(KeyframeSelector, RejectsLostAndDegradedByDefault) {
  rgbd_mapping_core::MappingKeyframeSelector selector({}); auto lost=pose(0); lost.state=rgbd_vo_core::TrackingState::LOST;
  EXPECT_FALSE(selector.evaluate(lost).accepted); auto degraded=pose(1); degraded.state=rgbd_vo_core::TrackingState::DEGRADED;
  EXPECT_FALSE(selector.evaluate(degraded).accepted);
}

TEST(MapEvaluator, IdenticalCloudHasZeroDistanceAndPerfectFscore) {
  auto a=cloud({point(0,0,0),point(1,0,0)}); const auto result=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(a,a);
  ASSERT_TRUE(result.success); EXPECT_DOUBLE_EQ(result.symmetric.rmse,0); EXPECT_DOUBLE_EQ(result.fscores.back().fscore,1);
}

TEST(MapEvaluator, FixedTranslationProducesKnownDistance) {
  const auto result=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(cloud({point(0,0,0)}),cloud({point(0.2F,0,0)}));
  ASSERT_TRUE(result.success); EXPECT_NEAR(result.symmetric.mean,0.2,1e-6); EXPECT_DOUBLE_EQ(result.fscores.back().fscore,0);
}

TEST(MapEvaluator, PartialOverlapHasExpectedFscore) {
  const auto result=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(
      cloud({point(0,0,0),point(1,0,0)}),cloud({point(0,0,0),point(2,0,0)}),{0.01});
  ASSERT_TRUE(result.success); EXPECT_NEAR(result.fscores[0].precision,0.5,1e-12); EXPECT_NEAR(result.fscores[0].fscore,0.5,1e-12);
}

TEST(MapEvaluator, CompletelyDisjointCloudsHaveZeroFscore) {
  const auto result=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(cloud({point(0,0,0)}),cloud({point(10,0,0)}),{0.1});
  ASSERT_TRUE(result.success); EXPECT_DOUBLE_EQ(result.fscores[0].fscore,0);
}

TEST(MapEvaluator, EmptyCloudFailsClearly) {
  auto empty=rgbd_mapping_core::Cloud::Ptr(new rgbd_mapping_core::Cloud);
  const auto result=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(empty,cloud({point(0,0,0)}));
  EXPECT_FALSE(result.success); EXPECT_EQ(result.failure_reason,"empty_map");
}

TEST(MapEvaluator, SinglePointAndDuplicateDensityAreFinite) {
  const auto result=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(
      cloud({point(-1,0,0),point(-1,0,0)}),cloud({point(-1,0,0)}));
  ASSERT_TRUE(result.success); EXPECT_TRUE(std::isfinite(result.symmetric.p95)); EXPECT_DOUBLE_EQ(result.symmetric.mean,0);
}

TEST(MapEvaluator, SymmetricMetricIsOrderIndependent) {
  auto a=cloud({point(0,0,0),point(1,0,0)}), b=cloud({point(0.2F,0,0)});
  const auto ab=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(a,b);
  const auto ba=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(b,a);
  EXPECT_NEAR(ab.symmetric.mean,ba.symmetric.mean,1e-12); EXPECT_NEAR(ab.symmetric.rmse,ba.symmetric.rmse,1e-12);
}

TEST(MapEvaluator, ThresholdBoundaryIsInclusive) {
  const auto result=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(
      cloud({point(0,0,0)}),cloud({point(0.1F,0,0)}),{0.100001});
  ASSERT_TRUE(result.success); EXPECT_DOUBLE_EQ(result.fscores[0].fscore,1);
}

TEST(MapEvaluator, DifferentDensityProducesValidPrecisionRecall) {
  const auto result=rgbd_mapping_core::MapConsistencyEvaluator::evaluate(
      cloud({point(0,0,0),point(0.01F,0,0),point(0.02F,0,0)}),cloud({point(0,0,0)}),{0.03});
  ASSERT_TRUE(result.success); EXPECT_DOUBLE_EQ(result.fscores[0].precision,1); EXPECT_DOUBLE_EQ(result.fscores[0].recall,1);
}

TEST(MappingConfig, RejectsOutOfRangeValues) {
  rgbd_mapping_core::MappingConfig config; std::string reason; EXPECT_TRUE(config.valid(&reason));
  config.pixel_stride=0; EXPECT_FALSE(config.valid(&reason)); EXPECT_EQ(reason,"invalid_pixel_stride");
}
