#include <cmath>
#include <filesystem>
#include <limits>

#include <gtest/gtest.h>

#include "rgbd_perception_core/core.hpp"

using namespace rgbd_perception_core;

namespace {
PointT point(float x, float y, float z)
{
  PointT p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}
}  // namespace

TEST(CameraModel, Validation)
{
  EXPECT_TRUE((CameraModel{100.0, 100.0, 50.0, 40.0, 100, 80}).valid());
  EXPECT_FALSE((CameraModel{0.0, 100.0, 50.0, 40.0, 100, 80}).valid());
  EXPECT_FALSE((CameraModel{100.0, 100.0, 50.0, 40.0, 0, 80}).valid());
}

TEST(Projector, KnownPixel16UAndColor)
{
  cv::Mat rgb(3, 3, CV_8UC3, cv::Scalar(1, 2, 3));
  cv::Mat depth(3, 3, CV_16UC1, cv::Scalar(0));
  depth.at<std::uint16_t>(2, 2) = 2000;
  auto cloud = RgbdProjector({0.001, 0.1, 3.0}).project(
    rgb, depth, {2.0, 2.0, 1.0, 1.0, 3, 3});
  ASSERT_EQ(cloud->size(), 1U);
  EXPECT_FLOAT_EQ((*cloud)[0].x, 1.0F);
  EXPECT_FLOAT_EQ((*cloud)[0].y, 1.0F);
  EXPECT_FLOAT_EQ((*cloud)[0].z, 2.0F);
  EXPECT_EQ((*cloud)[0].r, 3U);
  EXPECT_EQ((*cloud)[0].g, 2U);
  EXPECT_EQ((*cloud)[0].b, 1U);
}

TEST(Projector, FloatDepthAndInvalidValues)
{
  cv::Mat rgb(1, 5, CV_8UC3, cv::Scalar());
  cv::Mat depth(1, 5, CV_32FC1);
  depth.at<float>(0, 0) = 1.0F;
  depth.at<float>(0, 1) = std::numeric_limits<float>::quiet_NaN();
  depth.at<float>(0, 2) = std::numeric_limits<float>::infinity();
  depth.at<float>(0, 3) = 0.0F;
  depth.at<float>(0, 4) = 9.0F;
  auto cloud = RgbdProjector().project(rgb, depth, {1.0, 1.0, 0.0, 0.0, 5, 1});
  ASSERT_EQ(cloud->size(), 1U);
  EXPECT_FLOAT_EQ((*cloud)[0].z, 1.0F);
}

TEST(Projector, RejectsBadInput)
{
  EXPECT_THROW((RgbdProjector({0.0, 0.1, 2.0})), std::invalid_argument);
  RgbdProjector projector;
  cv::Mat rgb(2, 2, CV_8UC3);
  cv::Mat depth(3, 2, CV_16UC1);
  EXPECT_THROW(projector.project(rgb, depth, {1, 1, 0, 0, 2, 2}), std::invalid_argument);
  EXPECT_THROW(projector.project(rgb, rgb, {1, 1, 0, 0, 2, 2}), std::invalid_argument);
}

TEST(Projector, LocalDepthFilterRejectsIsolatedDeviation)
{
  cv::Mat rgb(3, 3, CV_8UC3, cv::Scalar());
  cv::Mat depth(3, 3, CV_16UC1, cv::Scalar(1000));
  depth.at<std::uint16_t>(1, 1) = 1100;
  ProjectionConfig config;
  config.use_local_depth_filter = true;
  config.local_depth_deviation_threshold = 0.03;
  const auto cloud = RgbdProjector(config).project(
    rgb, depth, {100.0, 100.0, 1.0, 1.0, 3, 3});
  EXPECT_EQ(cloud->size(), 8U);
  config.use_local_depth_filter = false;
  EXPECT_EQ(RgbdProjector(config).project(
    rgb, depth, {100.0, 100.0, 1.0, 1.0, 3, 3})->size(), 9U);
}

TEST(Preprocessor, CropsDepthAndReportsTiming)
{
  auto cloud = Cloud::Ptr(new Cloud);
  cloud->push_back(point(0, 0, 0.1F));
  cloud->push_back(point(0, 0, 1.0F));
  cloud->push_back(point(0, 0, 6.0F));
  PreprocessConfig config;
  config.use_voxel_filter = false;
  config.use_outlier_filter = false;
  StageTiming timing;
  auto output = CloudPreprocessor(config).process(cloud, &timing);
  ASSERT_EQ(output->size(), 1U);
  EXPECT_EQ(timing.input_points, 3U);
  EXPECT_EQ(timing.output_points, 1U);
  EXPECT_GE(timing.crop_ms, 0.0);
}

TEST(Preprocessor, VoxelGridReducesPoints)
{
  auto cloud = Cloud::Ptr(new Cloud);
  for (int i = 0; i < 100; ++i) {
    cloud->push_back(point(static_cast<float>(i) * 0.001F, 0, 1));
  }
  PreprocessConfig config;
  config.voxel_leaf_size = 0.05;
  config.use_outlier_filter = false;
  const auto output = CloudPreprocessor(config).process(cloud);
  EXPECT_LT(output->size(), cloud->size());
  EXPECT_GT(output->size(), 0U);
}

TEST(Preprocessor, EmptyAndInvalidConfiguration)
{
  EXPECT_TRUE(CloudPreprocessor().process(nullptr)->empty());
  PreprocessConfig bad;
  bad.min_depth = 2.0;
  bad.max_depth = 1.0;
  EXPECT_THROW((void)CloudPreprocessor{bad}, std::invalid_argument);
}

TEST(Plane, SegmentsKnownPlane)
{
  auto cloud = Cloud::Ptr(new Cloud);
  for (int x = 0; x < 20; ++x) {
    for (int y = 0; y < 20; ++y) {
      cloud->push_back(point(x * 0.02F, y * 0.02F, 1.0F));
    }
  }
  for (int i = 0; i < 30; ++i) {
    cloud->push_back(point(i * 0.005F, 0, 1.3F));
  }
  PlaneConfig config;
  config.distance_threshold = 0.01;
  const auto result = PlaneSegmenter(config).segment(cloud);
  EXPECT_TRUE(result.found);
  EXPECT_GT(result.plane->size(), 350U);
  EXPECT_GT(result.non_plane->size(), 20U);
}

TEST(Plane, EmptyAndNormalConstraintValidation)
{
  EXPECT_FALSE(PlaneSegmenter().segment(Cloud::Ptr(new Cloud)).found);
  PlaneConfig bad;
  bad.axis.setZero();
  EXPECT_THROW((void)PlaneSegmenter{bad}, std::invalid_argument);
}

TEST(Cluster, ExtractsTwoClustersAndAabb)
{
  auto cloud = Cloud::Ptr(new Cloud);
  for (int group = 0; group < 2; ++group) {
    for (int i = 0; i < 25; ++i) {
      cloud->push_back(point(group + i * 0.001F, i * 0.001F, 1.0F));
    }
  }
  ClusterConfig config;
  config.tolerance = 0.05;
  config.min_size = 10;
  config.max_size = 100;
  const auto obstacles = EuclideanObstacleClusterer(config).cluster(cloud);
  ASSERT_EQ(obstacles.size(), 2U);
  EXPECT_NEAR(obstacles[0].box.centroid.x(), 0.012, 1e-3);
  EXPECT_NEAR(obstacles[0].box.size.x(), 0.024, 1e-3);
  EXPECT_EQ(obstacles[0].box.points, 25U);
}

TEST(Cluster, EmptyAndParameterBounds)
{
  EXPECT_TRUE(EuclideanObstacleClusterer().cluster(nullptr).empty());
  EXPECT_FALSE(BoundingBoxEstimator::estimate(Cloud::Ptr(new Cloud)));
  ClusterConfig bad;
  bad.max_size = bad.min_size - 1;
  EXPECT_THROW((void)EuclideanObstacleClusterer{bad}, std::invalid_argument);
}

TEST(Grid, CoordinateConversionBoundaries)
{
  GridConfig config;
  config.resolution = 1.0;
  config.width = 4;
  config.height = 3;
  config.origin_x = -1.0;
  config.origin_y = -1.0;
  OccupancyGridProjector projector(config);
  EXPECT_EQ(projector.worldToCell(-1.0, -1.0), std::make_optional(std::make_pair(0, 0)));
  EXPECT_EQ(projector.worldToCell(0.0, 0.0), std::make_optional(std::make_pair(1, 1)));
  EXPECT_FALSE(projector.worldToCell(3.0, 0.0));
  EXPECT_FALSE(projector.worldToCell(std::numeric_limits<double>::quiet_NaN(), 0.0));
}

TEST(Grid, HeightFilterAndInflation)
{
  GridConfig config;
  config.resolution = 1.0;
  config.width = 5;
  config.height = 5;
  config.origin_x = -2.0;
  config.origin_y = -2.0;
  config.min_height = 0.2;
  config.max_height = 2.0;
  config.inflation_radius = 1.0;
  auto cloud = Cloud::Ptr(new Cloud);
  cloud->push_back(point(0, 0, 1));
  cloud->push_back(point(1, 1, 3));
  const auto grid = OccupancyGridProjector(config).project(cloud);
  EXPECT_EQ(grid.data[12], 100);
  EXPECT_EQ(grid.data[11], 100);
  EXPECT_EQ(grid.data[13], 100);
  EXPECT_EQ(grid.data[7], 100);
  EXPECT_EQ(grid.data[17], 100);
  EXPECT_EQ(grid.data[18], 0);
}

TEST(Grid, InvalidConfiguration)
{
  GridConfig bad;
  bad.resolution = 0;
  EXPECT_THROW((void)OccupancyGridProjector{bad}, std::invalid_argument);
}

TEST(Metrics, HandlesZeroAndComputesTotal)
{
  PipelineMetrics metrics;
  EXPECT_DOUBLE_EQ(metrics.reductionRatio(), 0.0);
  metrics.raw_points = 100;
  metrics.filtered_points = 40;
  metrics.projection_ms = 1;
  metrics.filtering_ms = 2;
  metrics.segmentation_ms = 3;
  metrics.clustering_ms = 4;
  EXPECT_DOUBLE_EQ(metrics.reductionRatio(), 0.6);
  EXPECT_DOUBLE_EQ(metrics.totalMs(), 10.0);
}

TEST(Calibration, YamlRoundTripAndValidation)
{
  const auto path = (std::filesystem::temp_directory_path() / "rgbd_calibration_test.yaml").string();
  CalibrationData input;
  input.camera_matrix = (cv::Mat_<double>(3, 3) << 100, 0, 50, 0, 100, 40, 0, 0, 1);
  input.distortion = cv::Mat::zeros(1, 5, CV_64F);
  input.image_width = 100;
  input.image_height = 80;
  input.mean_reprojection_error = 0.2;
  input.synthetic = true;
  ASSERT_TRUE(CalibrationEvaluator::writeYaml(path, input));
  const auto output = CalibrationEvaluator::readYaml(path);
  EXPECT_TRUE(output.synthetic);
  EXPECT_DOUBLE_EQ(output.camera_matrix.at<double>(0, 0), 100);
  std::filesystem::remove(path);
  EXPECT_THROW(CalibrationEvaluator::readYaml(path), std::runtime_error);
  EXPECT_FALSE(CalibrationEvaluator::writeYaml(path, CalibrationData{}));
}
