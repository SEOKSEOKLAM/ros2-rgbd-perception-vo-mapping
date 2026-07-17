#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "rgbd_perception_core/core.hpp"

namespace fs = std::filesystem;

int main(int argc, char ** argv)
{
  if (argc != 7 && argc != 8) {
    std::cerr << "Usage: camera_calibration_tool IMAGE_DIR INNER_ROWS INNER_COLS "
                 "SQUARE_SIZE_M OUTPUT_YAML PREVIEW_DIR [--synthetic]\n";
    return 2;
  }
  try {
    const fs::path image_directory = argv[1];
    const int rows = std::stoi(argv[2]);
    const int columns = std::stoi(argv[3]);
    const double square_size = std::stod(argv[4]);
    const fs::path output_yaml = argv[5];
    const fs::path preview_directory = argv[6];
    const bool synthetic = argc == 8 && std::string(argv[7]) == "--synthetic";
    if (argc == 8 && !synthetic) {
      throw std::invalid_argument("Unknown optional argument: " + std::string(argv[7]));
    }
    if (rows < 2 || columns < 2 || square_size <= 0.0) {
      throw std::invalid_argument("Board dimensions and square size must be positive");
    }
    if (!fs::is_directory(image_directory)) {
      throw std::invalid_argument("Image directory does not exist: " + image_directory.string());
    }

    std::vector<fs::path> paths;
    for (const auto & entry : fs::directory_iterator(image_directory)) {
      if (entry.is_regular_file()) {
        paths.push_back(entry.path());
      }
    }
    std::sort(paths.begin(), paths.end());

    std::vector<std::vector<cv::Point2f>> image_points;
    std::vector<cv::Mat> images;
    for (const auto & path : paths) {
      const cv::Mat image = cv::imread(path.string(), cv::IMREAD_COLOR);
      if (image.empty()) {
        continue;
      }
      cv::Mat gray;
      cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
      std::vector<cv::Point2f> corners;
      const bool found = cv::findChessboardCorners(
        gray, {columns, rows}, corners,
        cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
      if (!found) {
        std::cout << "rejected_no_corners=" << path.filename().string() << '\n';
        continue;
      }
      cv::cornerSubPix(
        gray, corners, {11, 11}, {-1, -1},
        {cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001});
      image_points.push_back(corners);
      images.push_back(image);
    }
    if (images.size() < 5U) {
      std::cerr << "Calibration failed: need at least 5 valid chessboard images, got "
                << images.size() << '\n';
      return 3;
    }

    std::vector<cv::Point3f> object_template;
    for (int row = 0; row < rows; ++row) {
      for (int column = 0; column < columns; ++column) {
        object_template.emplace_back(
          static_cast<float>(column * square_size),
          static_cast<float>(row * square_size), 0.0F);
      }
    }
    const std::vector<std::vector<cv::Point3f>> object_points(
      image_points.size(), object_template);
    cv::Mat camera_matrix = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat distortion;
    std::vector<cv::Mat> rotation_vectors;
    std::vector<cv::Mat> translation_vectors;
    const double rms = cv::calibrateCamera(
      object_points, image_points, images.front().size(), camera_matrix, distortion,
      rotation_vectors, translation_vectors);

    double error_sum = 0.0;
    for (std::size_t i = 0; i < object_points.size(); ++i) {
      std::vector<cv::Point2f> projected;
      cv::projectPoints(
        object_points[i], rotation_vectors[i], translation_vectors[i], camera_matrix,
        distortion, projected);
      const double error = cv::norm(image_points[i], projected, cv::NORM_L2) /
        std::sqrt(static_cast<double>(projected.size()));
      error_sum += error;
      std::cout << "view=" << i << " reprojection_rmse_px=" << error << '\n';
    }
    const double mean_error = error_sum / static_cast<double>(object_points.size());
    if (!std::isfinite(rms) || !std::isfinite(mean_error) || rms > 2.0 || mean_error > 2.0) {
      std::cerr << "Calibration failed quality gate: RMS=" << rms
                << " mean_view_RMSE=" << mean_error << " px (limit 2.0 px)\n";
      return 4;
    }

    if (!output_yaml.parent_path().empty()) {
      fs::create_directories(output_yaml.parent_path());
    }
    fs::create_directories(preview_directory);
    const rgbd_perception_core::CalibrationData calibration{
      camera_matrix, distortion, images.front().cols, images.front().rows, mean_error, synthetic};
    if (!rgbd_perception_core::CalibrationEvaluator::writeYaml(output_yaml.string(), calibration)) {
      throw std::runtime_error("Cannot write output YAML: " + output_yaml.string());
    }
    for (std::size_t i = 0; i < std::min<std::size_t>(images.size(), 5U); ++i) {
      cv::Mat undistorted;
      cv::Mat comparison;
      cv::undistort(images[i], undistorted, camera_matrix, distortion);
      cv::hconcat(images[i], undistorted, comparison);
      const auto path = preview_directory / ("before_after_" + std::to_string(i) + ".png");
      if (!cv::imwrite(path.string(), comparison)) {
        throw std::runtime_error("Cannot write preview: " + path.string());
      }
    }
    std::cout << "calibration_type=" << (synthetic ? "synthetic" : "real")
              << " rms_px=" << rms << " mean_view_rmse_px=" << mean_error
              << " valid_images=" << images.size() << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "Calibration failed: " << error.what() << '\n';
    return 1;
  }
}
