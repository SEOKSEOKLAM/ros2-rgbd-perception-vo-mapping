#pragma once

#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace rgbd_perception_core {

using PointT = pcl::PointXYZRGB;
using Cloud = pcl::PointCloud<PointT>;

struct CameraModel {
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
  int width{0}, height{0};
  bool valid() const;
};

struct ProjectionConfig {
  double depth_scale{0.001};
  double min_depth{0.2};
  double max_depth{5.0};
  bool use_local_depth_filter{false};
  double local_depth_deviation_threshold{0.03};
};

class RgbdProjector {
 public:
  explicit RgbdProjector(ProjectionConfig config = {});
  Cloud::Ptr project(const cv::Mat& rgb, const cv::Mat& depth, const CameraModel& camera) const;
 private: ProjectionConfig config_;
};

struct PreprocessConfig {
  double min_depth{0.2}, max_depth{5.0}, voxel_leaf_size{0.02};
  int mean_k{20}; double stddev_mul_threshold{1.0}, radius{0.05}; int min_neighbors{3};
  bool use_voxel_filter{true}, use_outlier_filter{true}, use_radius_filter{false};
  bool valid() const;
};
struct StageTiming { double crop_ms{0}, voxel_ms{0}, outlier_ms{0}; std::size_t input_points{0}, output_points{0}; };
class CloudPreprocessor {
 public: explicit CloudPreprocessor(PreprocessConfig config = {});
  Cloud::Ptr process(const Cloud::ConstPtr& input, StageTiming* timing = nullptr) const;
 private: PreprocessConfig config_;
};

struct PlaneConfig { double distance_threshold{0.025}; int max_iterations{100}; bool constrain_normal{false}; Eigen::Vector3f axis{0,0,1}; double eps_angle{0.35}; };
struct PlaneResult { bool found{false}; Cloud::Ptr plane{new Cloud}; Cloud::Ptr non_plane{new Cloud}; Eigen::Vector4f coefficients{0,0,0,0}; };
class PlaneSegmenter { public: explicit PlaneSegmenter(PlaneConfig config = {}); PlaneResult segment(const Cloud::ConstPtr& input) const; private: PlaneConfig config_; };

struct BoundingBox { Eigen::Vector3f centroid{0,0,0}; Eigen::Vector3f min{0,0,0}; Eigen::Vector3f max{0,0,0}; Eigen::Vector3f size{0,0,0}; std::size_t points{0}; };
class BoundingBoxEstimator { public: static std::optional<BoundingBox> estimate(const Cloud::ConstPtr& cloud); };
struct ClusterConfig { double tolerance{0.06}; int min_size{20}; int max_size{100000}; bool valid() const; };
struct Obstacle { int id{0}; BoundingBox box; Cloud::Ptr cloud{new Cloud}; };
class EuclideanObstacleClusterer { public: explicit EuclideanObstacleClusterer(ClusterConfig config = {}); std::vector<Obstacle> cluster(const Cloud::ConstPtr& input) const; private: ClusterConfig config_; };

struct GridConfig { double resolution{0.05}, origin_x{-5.0}, origin_y{-5.0}, min_height{-0.5}, max_height{2.0}, inflation_radius{0.1}; int width{200}, height{200}; bool valid() const; };
struct OccupancyGrid { int width{0}, height{0}; double resolution{0}, origin_x{0}, origin_y{0}; std::vector<int8_t> data; };
class OccupancyGridProjector {
 public: explicit OccupancyGridProjector(GridConfig config = {}); std::optional<std::pair<int,int>> worldToCell(double x, double y) const; OccupancyGrid project(const Cloud::ConstPtr& input) const;
 private: GridConfig config_;
};

struct PipelineMetrics { std::size_t raw_points{0}, filtered_points{0}; double projection_ms{0}, filtering_ms{0}, segmentation_ms{0}, clustering_ms{0}; double reductionRatio() const; double totalMs() const; };

struct CalibrationData { cv::Mat camera_matrix; cv::Mat distortion; int image_width{0}, image_height{0}; double mean_reprojection_error{0}; bool synthetic{false}; };
class CalibrationEvaluator { public: static bool writeYaml(const std::string& path, const CalibrationData& data); static CalibrationData readYaml(const std::string& path); };

}  // namespace rgbd_perception_core
