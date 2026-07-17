#include "rgbd_perception_core/core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <opencv2/core/persistence.hpp>
#include <pcl/common/common.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>

namespace rgbd_perception_core {
namespace {

double elapsedMs(const std::chrono::steady_clock::time_point & begin)
{
  return std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - begin).count();
}

void finalizeCloud(Cloud & cloud)
{
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1U;
  cloud.is_dense = false;
}

}  // namespace

bool CameraModel::valid() const
{
  return fx > 0.0 && fy > 0.0 && width > 0 && height > 0 &&
         std::isfinite(fx) && std::isfinite(fy) &&
         std::isfinite(cx) && std::isfinite(cy);
}

RgbdProjector::RgbdProjector(ProjectionConfig config) : config_(config)
{
  if (!(config_.depth_scale > 0.0 && config_.min_depth >= 0.0 &&
        config_.max_depth > config_.min_depth &&
        config_.local_depth_deviation_threshold > 0.0)) {
    throw std::invalid_argument("Invalid projection configuration");
  }
}

Cloud::Ptr RgbdProjector::project(
  const cv::Mat & rgb, const cv::Mat & depth, const CameraModel & camera) const
{
  if (!camera.valid()) {
    throw std::invalid_argument("Invalid camera model");
  }
  if (rgb.empty() || depth.empty()) {
    throw std::invalid_argument("RGB and depth images must be non-empty");
  }
  if (rgb.size() != depth.size() || rgb.cols != camera.width || rgb.rows != camera.height) {
    throw std::invalid_argument("RGB, depth, and camera dimensions must match");
  }
  if (rgb.type() != CV_8UC3) {
    throw std::invalid_argument("RGB image must be CV_8UC3/BGR8");
  }
  if (depth.type() != CV_16UC1 && depth.type() != CV_32FC1) {
    throw std::invalid_argument("Depth image must be CV_16UC1 or CV_32FC1");
  }

  auto cloud = Cloud::Ptr(new Cloud);
  cloud->reserve(static_cast<std::size_t>(depth.total()));
  const auto depthAt = [this, &depth](int row, int column) {
      return depth.type() == CV_16UC1 ?
        static_cast<double>(depth.at<std::uint16_t>(row, column)) * config_.depth_scale :
        static_cast<double>(depth.at<float>(row, column));
    };
  for (int v = 0; v < depth.rows; ++v) {
    for (int u = 0; u < depth.cols; ++u) {
      const double z = depthAt(v, u);
      if (!std::isfinite(z) || z <= 0.0 || z < config_.min_depth || z > config_.max_depth) {
        continue;
      }
      if (config_.use_local_depth_filter) {
        std::vector<double> neighborhood;
        neighborhood.reserve(9U);
        for (int dv = -1; dv <= 1; ++dv) {
          for (int du = -1; du <= 1; ++du) {
            const int neighbor_v = v + dv;
            const int neighbor_u = u + du;
            if (neighbor_v < 0 || neighbor_u < 0 ||
                neighbor_v >= depth.rows || neighbor_u >= depth.cols) {
              continue;
            }
            const double neighbor_z = depthAt(neighbor_v, neighbor_u);
            if (std::isfinite(neighbor_z) && neighbor_z > 0.0 &&
                neighbor_z >= config_.min_depth && neighbor_z <= config_.max_depth) {
              neighborhood.push_back(neighbor_z);
            }
          }
        }
        if (neighborhood.size() >= 5U) {
          const auto median_position = neighborhood.begin() +
            static_cast<std::ptrdiff_t>(neighborhood.size() / 2U);
          std::nth_element(neighborhood.begin(), median_position, neighborhood.end());
          if (std::abs(z - *median_position) > config_.local_depth_deviation_threshold) {
            continue;
          }
        }
      }
      const cv::Vec3b color = rgb.at<cv::Vec3b>(v, u);
      PointT point;
      point.x = static_cast<float>((static_cast<double>(u) - camera.cx) * z / camera.fx);
      point.y = static_cast<float>((static_cast<double>(v) - camera.cy) * z / camera.fy);
      point.z = static_cast<float>(z);
      point.b = color[0];
      point.g = color[1];
      point.r = color[2];
      cloud->push_back(point);
    }
  }
  finalizeCloud(*cloud);
  return cloud;
}

bool PreprocessConfig::valid() const
{
  return min_depth >= 0.0 && max_depth > min_depth && voxel_leaf_size > 0.0 &&
         mean_k > 1 && stddev_mul_threshold > 0.0 && radius > 0.0 && min_neighbors > 0;
}

CloudPreprocessor::CloudPreprocessor(PreprocessConfig config) : config_(config)
{
  if (!config_.valid()) {
    throw std::invalid_argument("Invalid preprocess configuration");
  }
}

Cloud::Ptr CloudPreprocessor::process(const Cloud::ConstPtr & input, StageTiming * timing) const
{
  if (timing != nullptr) {
    *timing = {};
    timing->input_points = input ? input->size() : 0U;
  }
  auto output = Cloud::Ptr(new Cloud);
  if (!input || input->empty()) {
    return output;
  }

  auto start = std::chrono::steady_clock::now();
  pcl::PassThrough<PointT> pass;
  pass.setInputCloud(input);
  pass.setFilterFieldName("z");
  pass.setFilterLimits(
    static_cast<float>(config_.min_depth), static_cast<float>(config_.max_depth));
  pass.filter(*output);
  if (timing != nullptr) {
    timing->crop_ms = elapsedMs(start);
  }

  if (config_.use_voxel_filter && !output->empty()) {
    start = std::chrono::steady_clock::now();
    auto filtered = Cloud::Ptr(new Cloud);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(output);
    const auto leaf = static_cast<float>(config_.voxel_leaf_size);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*filtered);
    output = filtered;
    if (timing != nullptr) {
      timing->voxel_ms = elapsedMs(start);
    }
  }

  if (config_.use_outlier_filter &&
      output->size() > static_cast<std::size_t>(config_.mean_k)) {
    start = std::chrono::steady_clock::now();
    auto filtered = Cloud::Ptr(new Cloud);
    pcl::StatisticalOutlierRemoval<PointT> sor;
    sor.setInputCloud(output);
    sor.setMeanK(config_.mean_k);
    sor.setStddevMulThresh(config_.stddev_mul_threshold);
    sor.filter(*filtered);
    output = filtered;
    if (timing != nullptr) {
      timing->outlier_ms += elapsedMs(start);
    }
  }

  if (config_.use_radius_filter && !output->empty()) {
    start = std::chrono::steady_clock::now();
    auto filtered = Cloud::Ptr(new Cloud);
    pcl::RadiusOutlierRemoval<PointT> radius;
    radius.setInputCloud(output);
    radius.setRadiusSearch(config_.radius);
    radius.setMinNeighborsInRadius(config_.min_neighbors);
    radius.filter(*filtered);
    output = filtered;
    if (timing != nullptr) {
      timing->outlier_ms += elapsedMs(start);
    }
  }

  finalizeCloud(*output);
  if (timing != nullptr) {
    timing->output_points = output->size();
  }
  return output;
}

PlaneSegmenter::PlaneSegmenter(PlaneConfig config) : config_(config)
{
  if (config_.distance_threshold <= 0.0 || config_.max_iterations <= 0 ||
      config_.eps_angle < 0.0 || !config_.axis.allFinite() || config_.axis.norm() == 0.0F) {
    throw std::invalid_argument("Invalid plane configuration");
  }
}

PlaneResult PlaneSegmenter::segment(const Cloud::ConstPtr & input) const
{
  PlaneResult result;
  if (!input || input->size() < 3U) {
    if (input) {
      *result.non_plane = *input;
    }
    return result;
  }

  auto indices = pcl::PointIndices::Ptr(new pcl::PointIndices);
  auto coefficients = pcl::ModelCoefficients::Ptr(new pcl::ModelCoefficients);
  pcl::SACSegmentation<PointT> segmentation;
  segmentation.setOptimizeCoefficients(true);
  segmentation.setMethodType(pcl::SAC_RANSAC);
  segmentation.setDistanceThreshold(config_.distance_threshold);
  segmentation.setMaxIterations(config_.max_iterations);
  segmentation.setModelType(
    config_.constrain_normal ? pcl::SACMODEL_PERPENDICULAR_PLANE : pcl::SACMODEL_PLANE);
  if (config_.constrain_normal) {
    segmentation.setAxis(config_.axis.normalized());
    segmentation.setEpsAngle(config_.eps_angle);
  }
  segmentation.setInputCloud(input);
  segmentation.segment(*indices, *coefficients);

  if (indices->indices.size() < 3U) {
    *result.non_plane = *input;
    return result;
  }
  pcl::ExtractIndices<PointT> extract;
  extract.setInputCloud(input);
  extract.setIndices(indices);
  extract.setNegative(false);
  extract.filter(*result.plane);
  extract.setNegative(true);
  extract.filter(*result.non_plane);
  result.found = true;
  if (coefficients->values.size() >= 4U) {
    for (int i = 0; i < 4; ++i) {
      result.coefficients[i] = coefficients->values[static_cast<std::size_t>(i)];
    }
  }
  return result;
}

std::optional<BoundingBox> BoundingBoxEstimator::estimate(const Cloud::ConstPtr & cloud)
{
  if (!cloud || cloud->empty()) {
    return std::nullopt;
  }
  PointT minimum;
  PointT maximum;
  pcl::getMinMax3D(*cloud, minimum, maximum);
  BoundingBox box;
  box.min = {minimum.x, minimum.y, minimum.z};
  box.max = {maximum.x, maximum.y, maximum.z};
  box.size = box.max - box.min;
  box.centroid = (box.max + box.min) * 0.5F;
  box.points = cloud->size();
  return box;
}

bool ClusterConfig::valid() const
{
  return tolerance > 0.0 && min_size > 0 && max_size >= min_size;
}

EuclideanObstacleClusterer::EuclideanObstacleClusterer(ClusterConfig config) : config_(config)
{
  if (!config_.valid()) {
    throw std::invalid_argument("Invalid cluster configuration");
  }
}

std::vector<Obstacle> EuclideanObstacleClusterer::cluster(const Cloud::ConstPtr & input) const
{
  std::vector<Obstacle> obstacles;
  if (!input || input->empty()) {
    return obstacles;
  }
  auto tree = pcl::search::KdTree<PointT>::Ptr(new pcl::search::KdTree<PointT>);
  tree->setInputCloud(input);
  std::vector<pcl::PointIndices> cluster_indices;
  pcl::EuclideanClusterExtraction<PointT> extraction;
  extraction.setClusterTolerance(config_.tolerance);
  extraction.setMinClusterSize(config_.min_size);
  extraction.setMaxClusterSize(config_.max_size);
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(input);
  extraction.extract(cluster_indices);

  int id = 0;
  for (const auto & indices : cluster_indices) {
    Obstacle obstacle;
    obstacle.id = id++;
    obstacle.cloud->reserve(indices.indices.size());
    for (const int point_index : indices.indices) {
      obstacle.cloud->push_back((*input)[static_cast<std::size_t>(point_index)]);
    }
    finalizeCloud(*obstacle.cloud);
    const auto box = BoundingBoxEstimator::estimate(obstacle.cloud);
    if (box) {
      obstacle.box = *box;
      obstacles.push_back(std::move(obstacle));
    }
  }
  return obstacles;
}

bool GridConfig::valid() const
{
  return resolution > 0.0 && width > 0 && height > 0 && max_height > min_height &&
         inflation_radius >= 0.0 && std::isfinite(origin_x) && std::isfinite(origin_y);
}

OccupancyGridProjector::OccupancyGridProjector(GridConfig config) : config_(config)
{
  if (!config_.valid()) {
    throw std::invalid_argument("Invalid grid configuration");
  }
}

std::optional<std::pair<int, int>> OccupancyGridProjector::worldToCell(
  double x, double y) const
{
  if (!std::isfinite(x) || !std::isfinite(y)) {
    return std::nullopt;
  }
  const int cell_x = static_cast<int>(std::floor((x - config_.origin_x) / config_.resolution));
  const int cell_y = static_cast<int>(std::floor((y - config_.origin_y) / config_.resolution));
  if (cell_x < 0 || cell_y < 0 || cell_x >= config_.width || cell_y >= config_.height) {
    return std::nullopt;
  }
  return std::make_pair(cell_x, cell_y);
}

OccupancyGrid OccupancyGridProjector::project(const Cloud::ConstPtr & input) const
{
  OccupancyGrid grid{
    config_.width, config_.height, config_.resolution, config_.origin_x, config_.origin_y,
    std::vector<int8_t>(static_cast<std::size_t>(config_.width * config_.height), 0)};
  if (!input) {
    return grid;
  }
  const int radius_cells = static_cast<int>(
    std::ceil(config_.inflation_radius / config_.resolution));
  for (const auto & point : *input) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
        point.z < config_.min_height || point.z > config_.max_height) {
      continue;
    }
    const auto cell = worldToCell(point.x, point.y);
    if (!cell) {
      continue;
    }
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        if (dx * dx + dy * dy > radius_cells * radius_cells) {
          continue;
        }
        const int x = cell->first + dx;
        const int y = cell->second + dy;
        if (x >= 0 && y >= 0 && x < grid.width && y < grid.height) {
          grid.data[static_cast<std::size_t>(y * grid.width + x)] = 100;
        }
      }
    }
  }
  return grid;
}

double PipelineMetrics::reductionRatio() const
{
  return raw_points == 0U ? 0.0 :
         1.0 - static_cast<double>(filtered_points) / static_cast<double>(raw_points);
}

double PipelineMetrics::totalMs() const
{
  return projection_ms + filtering_ms + segmentation_ms + clustering_ms;
}

bool CalibrationEvaluator::writeYaml(const std::string & path, const CalibrationData & data)
{
  if (data.camera_matrix.rows != 3 || data.camera_matrix.cols != 3 ||
      data.distortion.empty() || data.image_width <= 0 || data.image_height <= 0) {
    return false;
  }
  cv::FileStorage output(path, cv::FileStorage::WRITE);
  if (!output.isOpened()) {
    return false;
  }
  output << "calibration_type" << (data.synthetic ? "synthetic" : "real");
  output << "image_width" << data.image_width;
  output << "image_height" << data.image_height;
  output << "camera_matrix" << data.camera_matrix;
  output << "distortion_coefficients" << data.distortion;
  output << "mean_reprojection_error" << data.mean_reprojection_error;
  return true;
}

CalibrationData CalibrationEvaluator::readYaml(const std::string & path)
{
  cv::FileStorage input(path, cv::FileStorage::READ);
  if (!input.isOpened()) {
    throw std::runtime_error("Cannot open calibration YAML: " + path);
  }
  CalibrationData data;
  std::string calibration_type;
  input["calibration_type"] >> calibration_type;
  input["image_width"] >> data.image_width;
  input["image_height"] >> data.image_height;
  input["camera_matrix"] >> data.camera_matrix;
  input["distortion_coefficients"] >> data.distortion;
  input["mean_reprojection_error"] >> data.mean_reprojection_error;
  data.synthetic = calibration_type == "synthetic";
  if (data.camera_matrix.rows != 3 || data.camera_matrix.cols != 3 ||
      data.distortion.empty() || data.image_width <= 0 || data.image_height <= 0) {
    throw std::runtime_error("Invalid calibration YAML: " + path);
  }
  return data;
}

}  // namespace rgbd_perception_core
