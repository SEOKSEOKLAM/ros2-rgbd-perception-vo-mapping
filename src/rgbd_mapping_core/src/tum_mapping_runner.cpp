#include "rgbd_mapping_core/mapping.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>

namespace {

std::atomic<bool> interrupted{false};
void signalHandler(int) { interrupted.store(true); }

struct Arguments {
  std::filesystem::path dataset, trajectory, vo_metrics, config, output, keyframes;
  std::string mode;
};

Arguments parseArguments(int argc, char** argv) {
  Arguments args;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    auto value = [&]() { if (++i >= argc) throw std::runtime_error("missing value for " + option); return std::string(argv[i]); };
    if (option == "--dataset") args.dataset = value();
    else if (option == "--trajectory") args.trajectory = value();
    else if (option == "--vo-metrics") args.vo_metrics = value();
    else if (option == "--config") args.config = value();
    else if (option == "--output") args.output = value();
    else if (option == "--mode") args.mode = value();
    else if (option == "--keyframes") args.keyframes = value();
    else if (option == "--help") {
      std::cout << "tum_mapping_runner --mode estimated|no_motion|oracle --dataset PATH --trajectory FILE "
                   "--config FILE --output PATH [--vo-metrics CSV] [--keyframes CSV]\n";
      std::exit(0);
    } else throw std::runtime_error("unknown option: " + option);
  }
  if (args.dataset.empty() || args.trajectory.empty() || args.config.empty() || args.output.empty() ||
      (args.mode != "estimated" && args.mode != "no_motion" && args.mode != "oracle")) {
    throw std::runtime_error("required arguments missing or invalid mode");
  }
  if ((args.mode == "estimated" || args.mode == "no_motion") && args.vo_metrics.empty()) {
    throw std::runtime_error("estimated/no_motion mode requires --vo-metrics");
  }
  if ((args.mode == "no_motion" || args.mode == "oracle") && args.keyframes.empty()) {
    throw std::runtime_error("no_motion/oracle mode requires --keyframes from completed estimated map");
  }
  return args;
}

template <typename T>
void readValue(const cv::FileStorage& storage, const std::string& key, T& value) {
  const auto node = storage[key];
  if (!node.empty()) node >> value;
}

struct LoadedConfig { rgbd_mapping_core::CameraModel camera; rgbd_mapping_core::MappingConfig mapping; };

LoadedConfig loadConfig(const std::filesystem::path& path) {
  cv::FileStorage storage(path.string(), cv::FileStorage::READ);
  if (!storage.isOpened()) throw std::runtime_error("cannot open config");
  LoadedConfig c;
  readValue(storage, "camera_fx", c.camera.fx); readValue(storage, "camera_fy", c.camera.fy);
  readValue(storage, "camera_cx", c.camera.cx); readValue(storage, "camera_cy", c.camera.cy);
  readValue(storage, "camera_width", c.camera.width); readValue(storage, "camera_height", c.camera.height);
  readValue(storage, "min_depth_m", c.mapping.min_depth_m); readValue(storage, "max_depth_m", c.mapping.max_depth_m);
  readValue(storage, "depth_scale", c.mapping.depth_scale); readValue(storage, "pixel_stride", c.mapping.pixel_stride);
  readValue(storage, "frame_voxel_size_m", c.mapping.frame_voxel_size_m);
  readValue(storage, "map_voxel_size_m", c.mapping.map_voxel_size_m);
  readValue(storage, "enable_frame_voxel_filter", c.mapping.enable_frame_voxel_filter);
  readValue(storage, "enable_map_voxel_fusion", c.mapping.enable_map_voxel_fusion);
  readValue(storage, "color_fusion_mode", c.mapping.color_fusion_mode);
  int minimum_observations = static_cast<int>(c.mapping.minimum_observations_per_voxel);
  readValue(storage, "minimum_observations_per_voxel", minimum_observations);
  c.mapping.minimum_observations_per_voxel = static_cast<std::uint64_t>(minimum_observations);
  int maximum_voxels = static_cast<int>(c.mapping.maximum_voxels);
  readValue(storage, "maximum_voxels", maximum_voxels); c.mapping.maximum_voxels = maximum_voxels;
  readValue(storage, "keyframe_min_translation_m", c.mapping.keyframe_min_translation_m);
  readValue(storage, "keyframe_min_rotation_deg", c.mapping.keyframe_min_rotation_deg);
  readValue(storage, "keyframe_min_frame_gap", c.mapping.keyframe_min_frame_gap);
  readValue(storage, "keyframe_max_frame_gap", c.mapping.keyframe_max_frame_gap);
  readValue(storage, "minimum_vo_inlier_ratio", c.mapping.minimum_vo_inlier_ratio);
  readValue(storage, "maximum_vo_reprojection_rmse_px", c.mapping.maximum_vo_reprojection_rmse_px);
  readValue(storage, "accept_degraded_frames", c.mapping.accept_degraded_frames);
  readValue(storage, "association_max_difference_s", c.mapping.association_max_difference_s);
  readValue(storage, "evaluation_voxel_size_m", c.mapping.evaluation_voxel_size_m);
  std::string reason;
  if (!c.camera.valid() || !c.mapping.valid(&reason)) throw std::runtime_error("invalid config: " + reason);
  return c;
}

std::vector<std::size_t> readKeyframeIndices(const std::filesystem::path& path) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("cannot open keyframe CSV");
  std::vector<std::size_t> indices;
  std::string line;
  std::getline(stream, line);
  while (std::getline(stream, line)) {
    const auto comma = line.find(',');
    if (comma != std::string::npos) indices.push_back(std::stoull(line.substr(0, comma)));
  }
  return indices;
}

double quantile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  return values[static_cast<std::size_t>(fraction * (values.size() - 1))];
}

void writeSummary(const std::filesystem::path& path, const std::string& mode,
                  const rgbd_mapping_core::MapBuildResult& result,
                  double serialization_ms, std::uintmax_t pcd_size, std::uintmax_t ply_size) {
  std::vector<double> latency;
  for (const auto& metric : result.frame_metrics) if (metric.keyframe) latency.push_back(metric.total_mapping_ms);
  const double mean = latency.empty() ? 0.0 : std::accumulate(latency.begin(), latency.end(), 0.0) / latency.size();
  const double compression = result.raw_fused_point_count == 0 ? 0.0 :
      static_cast<double>(result.map->size()) / result.raw_fused_point_count;
  std::ofstream stream(path);
  stream << std::fixed << std::setprecision(9) << "{\n"
         << "  \"mode\": \"" << mode << "\",\n"
         << "  \"keyframe_count\": " << result.keyframes.size() << ",\n"
         << "  \"raw_fused_point_count\": " << result.raw_fused_point_count << ",\n"
         << "  \"final_map_point_count\": " << result.map->size() << ",\n"
         << "  \"peak_voxel_count\": " << result.peak_voxel_count << ",\n"
         << "  \"point_count_ratio_final_over_raw\": " << compression << ",\n"
         << "  \"compression_ratio_raw_over_final\": " << (compression > 0 ? 1.0 / compression : 0.0) << ",\n"
         << "  \"mapping_latency_mean_ms\": " << mean << ",\n"
         << "  \"mapping_latency_p50_ms\": " << quantile(latency, 0.50) << ",\n"
         << "  \"mapping_latency_p95_ms\": " << quantile(latency, 0.95) << ",\n"
         << "  \"total_build_time_s\": " << result.build_time_s << ",\n"
         << "  \"effective_keyframe_throughput_hz\": " << (result.build_time_s > 0 ? result.keyframes.size() / result.build_time_s : 0.0) << ",\n"
         << "  \"peak_rss_kb\": " << result.peak_rss_kb << ",\n"
         << "  \"serialization_ms\": " << serialization_ms << ",\n"
         << "  \"pcd_size_bytes\": " << pcd_size << ",\n"
         << "  \"ply_size_bytes\": " << ply_size << ",\n"
         << "  \"interrupted\": " << (interrupted.load() ? "true" : "false") << "\n}\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto args = parseArguments(argc, argv);
    const auto config = loadConfig(args.config);
    std::signal(SIGINT, signalHandler); std::signal(SIGTERM, signalHandler);
    rgbd_mapping_core::MappingDatasetReader reader(args.dataset);
    const auto rgbd = reader.associatedRgbd(config.mapping.association_max_difference_s);
    std::vector<rgbd_mapping_core::MappingPose> poses;
    if (args.mode == "oracle") poses = rgbd_mapping_core::MappingDatasetReader::readTumTrajectory(args.trajectory);
    else poses = rgbd_mapping_core::MappingDatasetReader::readVoTrajectoryWithMetrics(args.trajectory, args.vo_metrics);
    auto frames = rgbd_mapping_core::MappingDatasetReader::joinFramesAndPoses(
        rgbd, poses, config.mapping.association_max_difference_s);
    if (args.mode == "no_motion") for (auto& frame : frames) frame.T_world_camera = Eigen::Isometry3d::Identity();
    std::optional<std::vector<std::size_t>> fixed;
    if (!args.keyframes.empty()) fixed = readKeyframeIndices(args.keyframes);
    std::filesystem::create_directories(args.output);
    rgbd_mapping_core::MapFusionPipeline pipeline(config.camera, config.mapping);
    auto result = pipeline.build(frames, fixed);
    if (!result.success) throw std::runtime_error("map build failed: " + result.failure_reason);
    std::string reason;
    const auto serialization_begin = std::chrono::steady_clock::now();
    std::filesystem::path pcd_path, ply_path;
    if (args.mode == "estimated") {
      pcd_path = args.output / "estimated_vo_map.pcd"; ply_path = args.output / "estimated_vo_map.ply";
      if (!rgbd_mapping_core::MapSerializer::savePcdAscii(pcd_path, result.map, &reason) ||
          !rgbd_mapping_core::MapSerializer::savePlyAscii(ply_path, result.map, &reason)) throw std::runtime_error(reason);
      rgbd_mapping_core::writeFrameMetricsCsv(args.output / "frame_metrics.csv", result.frame_metrics);
      rgbd_mapping_core::writeKeyframesCsv(args.output / "keyframes.csv", result.frame_metrics, true);
      rgbd_mapping_core::writeKeyframesCsv(args.output / "selected_keyframes.csv", result.frame_metrics, true);
      rgbd_mapping_core::writeKeyframesCsv(args.output / "rejected_keyframes.csv", result.frame_metrics, false);
      rgbd_mapping_core::writeKeyframeTrajectory(args.output / "keyframe_trajectory.txt", result.keyframes);
    } else if (args.mode == "no_motion") {
      pcd_path = args.output / "no_motion_map.pcd";
      if (!rgbd_mapping_core::MapSerializer::savePcdAscii(pcd_path, result.map, &reason)) throw std::runtime_error(reason);
    } else {
      pcd_path = args.output / "gt_oracle_map.pcd";
      if (!rgbd_mapping_core::MapSerializer::savePcdAscii(pcd_path, result.map, &reason)) throw std::runtime_error(reason);
    }
    const double serialization_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - serialization_begin).count();
    const auto summary_name = args.mode == "estimated" ? "build_summary.json" : args.mode + "_summary.json";
    writeSummary(args.output / summary_name, args.mode, result, serialization_ms,
                 std::filesystem::file_size(pcd_path), ply_path.empty() ? 0 : std::filesystem::file_size(ply_path));
    std::cout << "mode=" << args.mode << " frames=" << frames.size() << " keyframes=" << result.keyframes.size()
              << " raw_points=" << result.raw_fused_point_count << " map_points=" << result.map->size() << '\n';
    return interrupted.load() ? 130 : 0;
  } catch (const std::exception& error) {
    std::cerr << "ERROR: " << error.what() << '\n'; return 1;
  }
}
