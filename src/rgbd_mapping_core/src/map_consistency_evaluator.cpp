#include "rgbd_mapping_core/mapping.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include <pcl/filters/voxel_grid.h>

namespace {

struct Arguments {
  std::filesystem::path estimated_map, no_motion_map, reference_map, estimated_trajectory,
      groundtruth_trajectory, output;
  double voxel_size{0.05}, max_difference{0.02};
};

Arguments parse(int argc, char** argv) {
  Arguments a;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    auto value = [&]() { if (++i >= argc) throw std::runtime_error("missing value"); return std::string(argv[i]); };
    if (option == "--estimated-map") a.estimated_map = value();
    else if (option == "--no-motion-map") a.no_motion_map = value();
    else if (option == "--reference-map") a.reference_map = value();
    else if (option == "--estimated-trajectory") a.estimated_trajectory = value();
    else if (option == "--groundtruth-trajectory") a.groundtruth_trajectory = value();
    else if (option == "--output") a.output = value();
    else if (option == "--voxel-size") a.voxel_size = std::stod(value());
    else if (option == "--max-difference") a.max_difference = std::stod(value());
    else throw std::runtime_error("unknown option: " + option);
  }
  if (a.estimated_map.empty() || a.no_motion_map.empty() || a.reference_map.empty() ||
      a.estimated_trajectory.empty() || a.groundtruth_trajectory.empty() || a.output.empty()) throw std::runtime_error("missing arguments");
  return a;
}

rgbd_mapping_core::Cloud::Ptr downsample(const rgbd_mapping_core::Cloud::ConstPtr& cloud, double size) {
  pcl::VoxelGrid<rgbd_mapping_core::PointT> filter;
  filter.setInputCloud(cloud);
  const float leaf = static_cast<float>(size); filter.setLeafSize(leaf, leaf, leaf);
  rgbd_mapping_core::Cloud::Ptr output(new rgbd_mapping_core::Cloud); filter.filter(*output); return output;
}

void writeStats(std::ostream& stream, const rgbd_mapping_core::DistanceStatistics& s, int indent) {
  const std::string pad(static_cast<std::size_t>(indent), ' ');
  stream << pad << "{\"mean\": " << s.mean << ", \"median\": " << s.median << ", \"rmse\": " << s.rmse
         << ", \"p90\": " << s.p90 << ", \"p95\": " << s.p95 << ", \"max\": " << s.max << "}";
}

void writeEvaluation(std::ostream& stream, const rgbd_mapping_core::MapEvaluationResult& e, int indent) {
  const std::string pad(static_cast<std::size_t>(indent), ' ');
  stream << pad << "{\n" << pad << "  \"estimated_points\": " << e.estimated_points << ",\n"
         << pad << "  \"reference_points\": " << e.reference_points << ",\n";
  stream << pad << "  \"estimated_to_reference_m\": "; writeStats(stream, e.estimated_to_reference, 0); stream << ",\n";
  stream << pad << "  \"reference_to_estimated_m\": "; writeStats(stream, e.reference_to_estimated, 0); stream << ",\n";
  stream << pad << "  \"symmetric_m\": "; writeStats(stream, e.symmetric, 0); stream << ",\n";
  stream << pad << "  \"chamfer_style_mean_m\": " << e.chamfer_style_mean_m << ",\n";
  stream << pad << "  \"threshold_metrics\": [\n";
  for (std::size_t i = 0; i < e.fscores.size(); ++i) {
    const auto& f = e.fscores[i];
    stream << pad << "    {\"threshold_m\": " << f.threshold_m << ", \"precision\": " << f.precision
           << ", \"recall\": " << f.recall << ", \"fscore\": " << f.fscore << "}" << (i + 1 == e.fscores.size() ? "\n" : ",\n");
  }
  stream << pad << "  ]\n" << pad << "}";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto args = parse(argc, argv);
    std::string reason;
    auto estimated = rgbd_mapping_core::MapSerializer::loadPcd(args.estimated_map, &reason);
    auto no_motion = rgbd_mapping_core::MapSerializer::loadPcd(args.no_motion_map, &reason);
    auto reference = rgbd_mapping_core::MapSerializer::loadPcd(args.reference_map, &reason);
    if (estimated->empty() || no_motion->empty() || reference->empty()) throw std::runtime_error("map load failed: " + reason);
    const auto estimated_trajectory = rgbd_mapping_core::MappingDatasetReader::readTumTrajectory(args.estimated_trajectory);
    const auto groundtruth = rgbd_mapping_core::MappingDatasetReader::readTumTrajectory(args.groundtruth_trajectory);
    const auto alignment = rgbd_mapping_core::trajectorySe3Alignment(estimated_trajectory, groundtruth, args.max_difference);
    auto aligned_estimated = rgbd_mapping_core::MapFusionPipeline::transformCloud(estimated, alignment);
    auto aligned_no_motion = rgbd_mapping_core::MapFusionPipeline::transformCloud(no_motion, alignment);
    auto eval_estimated = rgbd_mapping_core::MapConsistencyEvaluator::evaluate(
        downsample(aligned_estimated, args.voxel_size), downsample(reference, args.voxel_size));
    auto eval_no_motion = rgbd_mapping_core::MapConsistencyEvaluator::evaluate(
        downsample(aligned_no_motion, args.voxel_size), downsample(reference, args.voxel_size));
    if (!eval_estimated.success || !eval_no_motion.success) throw std::runtime_error("evaluation failed");
    std::filesystem::create_directories(args.output.parent_path());
    std::ofstream stream(args.output);
    stream << std::fixed << std::setprecision(9) << "{\n  \"alignment\": \"trajectory_SE3_no_scale\",\n"
           << "  \"alignment_scale\": 1.0,\n  \"evaluation_voxel_size_m\": " << args.voxel_size << ",\n"
           << "  \"estimated_vo_map\": "; writeEvaluation(stream, eval_estimated, 2);
    stream << ",\n  \"no_motion_map\": "; writeEvaluation(stream, eval_no_motion, 2);
    const auto estimated_f = eval_estimated.fscores.back().fscore;
    const auto baseline_f = eval_no_motion.fscores.back().fscore;
    stream << ",\n  \"estimated_beats_no_motion_fscore_0_10\": " << (estimated_f > baseline_f ? "true" : "false")
           << "\n}\n";
    std::cout << "estimated_fscore_0.10=" << estimated_f << " no_motion_fscore_0.10=" << baseline_f
              << " estimated_symmetric_p95=" << eval_estimated.symmetric.p95 << '\n';
    return 0;
  } catch (const std::exception& error) { std::cerr << "ERROR: " << error.what() << '\n'; return 1; }
}
