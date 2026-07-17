#include "rgbd_vo_core/vo.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>

#include <opencv2/imgcodecs.hpp>

namespace {

std::atomic<bool> stop_requested{false};

void handleSignal(int) { stop_requested.store(true); }

struct Arguments {
  std::filesystem::path dataset;
  std::filesystem::path config;
  std::filesystem::path output;
  std::size_t max_frames{0};
};

Arguments parseArguments(int argc, char** argv) {
  Arguments arguments;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    auto require_value = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error("missing value for " + option);
      return argv[i];
    };
    if (option == "--dataset") arguments.dataset = require_value();
    else if (option == "--config") arguments.config = require_value();
    else if (option == "--output") arguments.output = require_value();
    else if (option == "--max-frames") arguments.max_frames = std::stoull(require_value());
    else if (option == "--help") {
      std::cout << "tum_rgbd_vo_runner --dataset PATH --config FILE --output PATH [--max-frames N]\n";
      std::exit(0);
    } else throw std::runtime_error("unknown option: " + option);
  }
  if (arguments.dataset.empty() || arguments.config.empty() || arguments.output.empty()) {
    throw std::runtime_error("--dataset, --config and --output are required");
  }
  return arguments;
}

template <typename T>
void readIfPresent(const cv::FileStorage& storage, const std::string& key, T& value) {
  const cv::FileNode node = storage[key];
  if (!node.empty()) node >> value;
}

struct RunnerConfig {
  rgbd_vo_core::CameraModel camera;
  rgbd_vo_core::OrbConfig orb;
  rgbd_vo_core::MatcherConfig matcher;
  rgbd_vo_core::DepthConfig depth;
  rgbd_vo_core::PnPConfig pnp;
  rgbd_vo_core::MotionConfig motion;
  double association_max_difference{0.02};
  int max_consecutive_failures{3};
};

RunnerConfig loadConfig(const std::filesystem::path& path) {
  cv::FileStorage storage(path.string(), cv::FileStorage::READ);
  if (!storage.isOpened()) throw std::runtime_error("cannot open config: " + path.string());
  RunnerConfig c;
  readIfPresent(storage, "camera_fx", c.camera.fx);
  readIfPresent(storage, "camera_fy", c.camera.fy);
  readIfPresent(storage, "camera_cx", c.camera.cx);
  readIfPresent(storage, "camera_cy", c.camera.cy);
  readIfPresent(storage, "camera_width", c.camera.width);
  readIfPresent(storage, "camera_height", c.camera.height);
  readIfPresent(storage, "association_max_difference", c.association_max_difference);
  readIfPresent(storage, "orb_nfeatures", c.orb.nfeatures);
  readIfPresent(storage, "orb_scale_factor", c.orb.scale_factor);
  readIfPresent(storage, "orb_nlevels", c.orb.nlevels);
  readIfPresent(storage, "orb_edge_threshold", c.orb.edge_threshold);
  readIfPresent(storage, "orb_first_level", c.orb.first_level);
  readIfPresent(storage, "orb_wta_k", c.orb.wta_k);
  readIfPresent(storage, "orb_score_type", c.orb.score_type);
  readIfPresent(storage, "orb_patch_size", c.orb.patch_size);
  readIfPresent(storage, "orb_fast_threshold", c.orb.fast_threshold);
  readIfPresent(storage, "orb_use_clahe", c.orb.use_clahe);
  readIfPresent(storage, "matcher_ratio_threshold", c.matcher.ratio_threshold);
  readIfPresent(storage, "matcher_use_mutual_check", c.matcher.use_mutual_check);
  readIfPresent(storage, "matcher_max_hamming_distance", c.matcher.max_hamming_distance);
  readIfPresent(storage, "matcher_min_raw_matches", c.matcher.min_raw_matches);
  readIfPresent(storage, "matcher_min_valid_correspondences", c.matcher.min_valid_correspondences);
  readIfPresent(storage, "depth_scale", c.depth.depth_scale);
  readIfPresent(storage, "min_depth", c.depth.min_depth);
  readIfPresent(storage, "max_depth", c.depth.max_depth);
  readIfPresent(storage, "pnp_min_correspondences", c.pnp.min_correspondences);
  readIfPresent(storage, "pnp_min_inliers", c.pnp.min_inliers);
  readIfPresent(storage, "pnp_min_inlier_ratio", c.pnp.min_inlier_ratio);
  readIfPresent(storage, "pnp_ransac_iterations", c.pnp.ransac_iterations);
  readIfPresent(storage, "pnp_reprojection_error_px", c.pnp.reprojection_error_px);
  readIfPresent(storage, "pnp_confidence", c.pnp.confidence);
  readIfPresent(storage, "pnp_method", c.pnp.pnp_method);
  readIfPresent(storage, "pnp_enable_refine_lm", c.pnp.enable_refine_lm);
  int random_seed = static_cast<int>(c.pnp.random_seed);
  readIfPresent(storage, "random_seed", random_seed);
  c.pnp.random_seed = static_cast<unsigned int>(random_seed);
  readIfPresent(storage, "motion_min_inliers", c.motion.min_inliers);
  readIfPresent(storage, "motion_min_inlier_ratio", c.motion.min_inlier_ratio);
  readIfPresent(storage, "motion_max_reprojection_rmse_px", c.motion.max_reprojection_rmse_px);
  readIfPresent(storage, "motion_max_translation_m", c.motion.max_translation_m);
  readIfPresent(storage, "motion_max_rotation_deg", c.motion.max_rotation_deg);
  readIfPresent(storage, "max_consecutive_failures", c.max_consecutive_failures);
  if (!c.camera.valid()) throw std::runtime_error("invalid camera model in config");
  return c;
}

double milliseconds(std::chrono::steady_clock::time_point begin,
                    std::chrono::steady_clock::time_point end) {
  return std::chrono::duration<double, std::milli>(end - begin).count();
}

double quantile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const auto index = static_cast<std::size_t>(fraction * static_cast<double>(values.size() - 1));
  return values[index];
}

void writeRunSummary(const std::filesystem::path& path, std::size_t input_frames,
                     const std::vector<rgbd_vo_core::AssociatedFrame>& associated,
                     const std::vector<rgbd_vo_core::TrajectoryPose>& trajectory,
                     const std::vector<rgbd_vo_core::VoFrameMetrics>& metrics,
                     double processing_seconds, bool interrupted) {
  int tracking = 0, degraded = 0, lost = 0;
  std::size_t longest = 0, current = 0;
  std::vector<double> latency;
  for (const auto& item : metrics) {
    latency.push_back(item.total_latency_ms);
    if (item.tracking_state == rgbd_vo_core::TrackingState::TRACKING) {
      ++tracking;
      longest = std::max(longest, ++current);
    } else {
      current = 0;
      if (item.tracking_state == rgbd_vo_core::TrackingState::DEGRADED) ++degraded;
      if (item.tracking_state == rgbd_vo_core::TrackingState::LOST) ++lost;
    }
  }
  const double latency_mean = latency.empty() ? 0.0 :
      std::accumulate(latency.begin(), latency.end(), 0.0) / static_cast<double>(latency.size());
  double max_association_difference = 0.0;
  for (const auto& item : associated) max_association_difference = std::max(max_association_difference, item.time_difference);
  const double coverage = associated.empty() ? 0.0 :
      static_cast<double>(trajectory.size()) / static_cast<double>(associated.size());
  const double sequence_duration = associated.size() < 2 ? 0.0 :
      associated.back().rgb.timestamp - associated.front().rgb.timestamp;
  std::ofstream stream(path);
  stream << std::fixed << std::setprecision(9)
         << "{\n"
         << "  \"input_rgb_frames\": " << input_frames << ",\n"
         << "  \"associated_rgbd_frames\": " << associated.size() << ",\n"
         << "  \"estimated_pose_count\": " << trajectory.size() << ",\n"
         << "  \"coverage_ratio\": " << coverage << ",\n"
         << "  \"max_association_difference_seconds\": " << max_association_difference << ",\n"
         << "  \"tracking_frames\": " << tracking << ",\n"
         << "  \"degraded_frames\": " << degraded << ",\n"
         << "  \"lost_frames\": " << lost << ",\n"
         << "  \"longest_tracking_segment\": " << longest << ",\n"
         << "  \"latency_mean_ms\": " << latency_mean << ",\n"
         << "  \"latency_p50_ms\": " << quantile(latency, 0.50) << ",\n"
         << "  \"latency_p95_ms\": " << quantile(latency, 0.95) << ",\n"
         << "  \"processing_duration_seconds\": " << processing_seconds << ",\n"
         << "  \"sequence_duration_seconds\": " << sequence_duration << ",\n"
         << "  \"throughput_fps\": " << (processing_seconds > 0.0 ? metrics.size() / processing_seconds : 0.0) << ",\n"
         << "  \"real_time_factor\": " << (processing_seconds > 0.0 ? sequence_duration / processing_seconds : 0.0) << ",\n"
         << "  \"interrupted\": " << (interrupted ? "true" : "false") << "\n"
         << "}\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto arguments = parseArguments(argc, argv);
    const auto config = loadConfig(arguments.config);
    rgbd_vo_core::TumDatasetReader reader(arguments.dataset);
    std::string validation_reason;
    if (!reader.validate(&validation_reason)) throw std::runtime_error("dataset invalid: " + validation_reason);
    const auto rgb = reader.readList("rgb.txt");
    const auto depth = reader.readList("depth.txt");
    rgbd_vo_core::TimestampAssociator associator(config.association_max_difference);
    auto associated = associator.associate(rgb, depth);
    if (arguments.max_frames > 0 && associated.size() > arguments.max_frames) associated.resize(arguments.max_frames);
    if (associated.empty()) throw std::runtime_error("no RGB-D pairs associated");
    std::filesystem::create_directories(arguments.output);
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    rgbd_vo_core::OrbFeatureExtractor extractor(config.orb);
    rgbd_vo_core::FeatureMatcher matcher(config.matcher);
    rgbd_vo_core::DepthCorrespondenceBuilder depth_builder(config.depth);
    rgbd_vo_core::PnPPoseEstimator pnp(config.pnp);
    rgbd_vo_core::MotionValidator motion_validator(config.motion);
    rgbd_vo_core::PoseAccumulator accumulator;
    rgbd_vo_core::VoStateMachine state_machine(config.max_consecutive_failures);
    std::vector<rgbd_vo_core::TrajectoryPose> trajectory;
    std::vector<rgbd_vo_core::VoFrameMetrics> all_metrics;

    rgbd_vo_core::FrameData reference_frame;
    rgbd_vo_core::FeatureFrame reference_features;
    bool initialized = false;
    const auto run_begin = std::chrono::steady_clock::now();

    for (std::size_t index = 0; index < associated.size() && !stop_requested.load(); ++index) {
      const auto frame_begin = std::chrono::steady_clock::now();
      rgbd_vo_core::VoFrameMetrics metrics;
      metrics.frame_index = index;
      metrics.timestamp = associated[index].rgb.timestamp;
      rgbd_vo_core::FrameData current;
      current.timestamp = associated[index].rgb.timestamp;
      current.frame_index = index;
      current.camera = config.camera;
      current.color = cv::imread(associated[index].rgb.path.string(), cv::IMREAD_COLOR);
      current.depth = cv::imread(associated[index].depth.path.string(), cv::IMREAD_UNCHANGED);
      if (current.color.empty() || current.depth.empty()) {
        metrics.failure_reason = "image_read_failed";
        metrics.tracking_state = state_machine.update(false);
        metrics.total_latency_ms = milliseconds(frame_begin, std::chrono::steady_clock::now());
        all_metrics.push_back(metrics);
        continue;
      }
      const auto extract_begin = std::chrono::steady_clock::now();
      auto current_features = extractor.extract(current);
      const auto extract_end = std::chrono::steady_clock::now();
      metrics.extraction_latency_ms = milliseconds(extract_begin, extract_end);
      metrics.keypoints_current = static_cast<int>(current_features.keypoints.size());

      if (!initialized) {
        reference_frame = current;
        reference_features = current_features;
        initialized = true;
        metrics.tracking_state = state_machine.initialize();
        metrics.total_latency_ms = milliseconds(frame_begin, std::chrono::steady_clock::now());
        trajectory.push_back({current.timestamp, accumulator.pose(), metrics.tracking_state, 0});
        all_metrics.push_back(metrics);
        continue;
      }

      metrics.keypoints_previous = static_cast<int>(reference_features.keypoints.size());
      const auto match_begin = std::chrono::steady_clock::now();
      auto matches = matcher.match(reference_features, current_features);
      const auto match_end = std::chrono::steady_clock::now();
      metrics.matching_latency_ms = milliseconds(match_begin, match_end);
      metrics.raw_matches = matches.raw_match_count;
      metrics.ratio_matches = matches.ratio_test_match_count;
      metrics.mutual_matches = matches.mutual_match_count;

      const auto depth_begin = std::chrono::steady_clock::now();
      matches = depth_builder.build(matches, reference_features, current_features,
                                    reference_frame.depth, config.camera);
      const auto depth_end = std::chrono::steady_clock::now();
      metrics.depth_build_latency_ms = milliseconds(depth_begin, depth_end);
      metrics.valid_depth_correspondences = matches.valid_depth_correspondence_count;

      const auto pnp_begin = std::chrono::steady_clock::now();
      auto estimate = pnp.estimate(matches.points_previous_3d, matches.points_current_2d, config.camera);
      const auto pnp_end = std::chrono::steady_clock::now();
      metrics.pnp_latency_ms = milliseconds(pnp_begin, pnp_end);
      metrics.pnp_inliers = estimate.inlier_count;
      metrics.inlier_ratio = estimate.inlier_ratio;
      metrics.reprojection_rmse_px = estimate.reprojection.rmse;
      metrics.translation_norm_m = estimate.T_current_previous.translation().norm();
      metrics.rotation_angle_deg = rgbd_vo_core::MotionValidator::rotationAngleDeg(
          estimate.T_current_previous.rotation());
      std::string failure_reason;
      const bool valid_motion = motion_validator.validate(estimate, &failure_reason);
      if (valid_motion) {
        const bool degraded = estimate.inlier_ratio < std::max(0.4, config.motion.min_inlier_ratio) ||
                              estimate.inlier_count < config.motion.min_inliers * 2;
        metrics.tracking_state = state_machine.update(true, degraded);
        const auto pose = accumulator.accumulate(estimate.T_current_previous);
        trajectory.push_back({current.timestamp, pose, metrics.tracking_state, 0});
        reference_frame = current;
        reference_features = current_features;
      } else {
        metrics.failure_reason = failure_reason;
        metrics.tracking_state = state_machine.update(false);
      }
      metrics.total_latency_ms = milliseconds(frame_begin, std::chrono::steady_clock::now());
      all_metrics.push_back(metrics);
      if (index % 100 == 0) {
        std::cout << "frame=" << index << " poses=" << trajectory.size()
                  << " state=" << rgbd_vo_core::toString(metrics.tracking_state) << '\n';
      }
    }

    const double processing_seconds = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - run_begin).count();
    std::string writer_reason;
    if (!rgbd_vo_core::TrajectoryWriter::writeTum(arguments.output / "estimated_trajectory.txt",
                                                   trajectory, &writer_reason)) {
      throw std::runtime_error("trajectory write failed: " + writer_reason);
    }
    if (!rgbd_vo_core::writeFrameMetricsCsv(arguments.output / "frame_metrics.csv", all_metrics) ||
        !rgbd_vo_core::writeFailureEventsCsv(arguments.output / "failure_events.csv", all_metrics)) {
      throw std::runtime_error("metrics write failed");
    }
    writeRunSummary(arguments.output / "run_summary.json", rgb.size(), associated, trajectory,
                    all_metrics, processing_seconds, stop_requested.load());
    std::cout << "completed associated=" << associated.size() << " poses=" << trajectory.size()
              << " output=" << arguments.output << '\n';
    return stop_requested.load() ? 130 : 0;
  } catch (const std::exception& error) {
    std::cerr << "ERROR: " << error.what() << '\n';
    return 1;
  }
}
