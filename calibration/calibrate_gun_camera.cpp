#include <Eigen/Geometry>
#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cfloat>
#include <filesystem>
#include <fstream>
#include <memory>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <thread>
#include <vector>

#include "io/camera.hpp"
#include "io/ros2/cod_bridge.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"

using namespace std::chrono_literals;

namespace
{
struct Sample
{
  std::vector<cv::Point2f> image_points;
  Eigen::Quaterniond q_world_gun;
};

std::vector<cv::Point3f> board_points(int cols, int rows, float spacing_mm)
{
  std::vector<cv::Point3f> points;
  points.reserve(static_cast<size_t>(cols * rows));
  for (int row = 0; row < rows; ++row)
    for (int col = 0; col < cols; ++col)
      points.emplace_back(col * spacing_mm, row * spacing_mm, 0.0f);
  return points;
}
bool find_board(const cv::Mat & image, const cv::Size & pattern, std::vector<cv::Point2f> & points)
{
  if (cv::findCirclesGrid(
        image, pattern, points, cv::CALIB_CB_SYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING))
    return true;
  cv::Mat gray, enhanced;
  cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  cv::createCLAHE(2.0, cv::Size(8, 8))->apply(gray, enhanced);
  points.clear();
  return cv::findCirclesGrid(
    enhanced, pattern, points, cv::CALIB_CB_SYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING);
}

std::vector<double> matrix_data(const cv::Mat & matrix)
{
  cv::Mat continuous = matrix.isContinuous() ? matrix : matrix.clone();
  return std::vector<double>(continuous.begin<double>(), continuous.end<double>());
}

bool calibrate(
  const std::vector<Sample> & samples, const std::vector<cv::Point3f> & object_points,
  const cv::Size & image_size, const std::string & output_path)
{
  if (samples.size() < 8) {
    fmt::print(stderr, "need at least 8 diverse samples, got {}\n", samples.size());
    return false;
  }
  std::vector<std::vector<cv::Point3f>> object_sets(samples.size(), object_points);
  std::vector<std::vector<cv::Point2f>> image_sets;
  for (const auto & sample : samples) image_sets.push_back(sample.image_points);

  cv::Mat camera_matrix, distort_coeffs;
  std::vector<cv::Mat> target_to_camera_rvecs, target_to_camera_tvecs;
  const auto criteria =
    cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, DBL_EPSILON);
  const double rms = cv::calibrateCamera(
    object_sets, image_sets, image_size, camera_matrix, distort_coeffs,
    target_to_camera_rvecs, target_to_camera_tvecs, cv::CALIB_FIX_K3, criteria);

  std::vector<cv::Mat> gun_to_world_rotations, gun_to_world_translations;
  gun_to_world_rotations.reserve(samples.size());
  gun_to_world_translations.reserve(samples.size());
  for (const auto & sample : samples) {
    cv::Mat rotation;
    cv::eigen2cv(sample.q_world_gun.toRotationMatrix(), rotation);
    gun_to_world_rotations.push_back(rotation);
    gun_to_world_translations.push_back(cv::Mat::zeros(3, 1, CV_64F));
  }

  cv::Mat camera_to_gun_rotation, camera_to_gun_translation;
  cv::calibrateHandEye(
    gun_to_world_rotations, gun_to_world_translations, target_to_camera_rvecs,
    target_to_camera_tvecs, camera_to_gun_rotation, camera_to_gun_translation,
    cv::CALIB_HAND_EYE_PARK);

  YAML::Emitter output;
  output << YAML::BeginMap;
  output << YAML::Key << "sample_count" << YAML::Value << samples.size();
  output << YAML::Key << "reprojection_rms_px" << YAML::Value << rms;
  output << YAML::Key << "camera_matrix" << YAML::Value << YAML::Flow
         << matrix_data(camera_matrix);
  output << YAML::Key << "distort_coeffs" << YAML::Value << YAML::Flow
         << matrix_data(distort_coeffs);
  output << YAML::Key << "R_camera2gun" << YAML::Value << YAML::Flow
         << matrix_data(camera_to_gun_rotation);
  output << YAML::Key << "rotation_only" << YAML::Value << true;
  output << YAML::EndMap;

  std::ofstream file(output_path);
  if (!file) throw std::runtime_error("cannot write " + output_path);
  file << output.c_str() << '\n';
  fmt::print("calibration written to {} (RMS {:.4f}px, {} samples)\n", output_path, rms,
             samples.size());
  return true;
}
}  // namespace

int main(int argc, char * argv[])
{
  const std::string keys =
    "{help h usage ? |                               | show help }"
    "{@config-path   | configs/gun_camera_calibration.yaml | camera/board yaml }"
    "{output o       | /tmp/gun_camera_calibration.yaml | result yaml }"
    "{dataset d      | assets/gun_camera_calibration | captured images }";
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>(0);
  const auto output_path = cli.get<std::string>("output");
  const auto dataset_path = cli.get<std::string>("dataset");
  const auto config = YAML::LoadFile(config_path);
  const int cols = config["pattern_cols"].as<int>();
  const int rows = config["pattern_rows"].as<int>();
  const float spacing_mm = config["center_distance_mm"].as<float>();
  const cv::Size pattern(cols, rows);
  const auto object_points = board_points(cols, rows, spacing_mm);
  std::filesystem::create_directories(dataset_path);

  rclcpp::init(argc, argv);
  auto bridge = std::make_shared<io::CodBridge>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  std::thread spin_thread([&executor]() { executor.spin(); });

  int result = 0;
  try {
    io::Camera camera(config_path);
    if (!bridge->wait_for_pose(5s)) throw std::runtime_error("no /autoaim/pose within 5s");
    fmt::print("s=save sample, c=calibrate, q=quit; use at least 8 diverse gun/board poses\n");

    std::vector<Sample> samples;
    cv::Mat image;
    cv::Size image_size;
    std::chrono::steady_clock::time_point image_time;
    cv::namedWindow("gun_camera_calibration", cv::WINDOW_NORMAL);
    while (rclcpp::ok()) {
      camera.read(image, image_time);
      if (image.empty()) continue;
      image_size = image.size();
      std::vector<cv::Point2f> points;
      const bool board_found = find_board(image, pattern, points);
      const bool pose_ready = bridge->full_pose_fresh();
      cv::Mat drawing = image.clone();
      if (board_found) cv::drawChessboardCorners(drawing, pattern, points, true);
      const std::string status = fmt::format(
        "board={} pose={} samples={}", board_found ? "OK" : "NO",
        pose_ready ? "0x1022" : "WAIT", samples.size());
      cv::putText(
        drawing, status, {15, 35}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
        board_found && pose_ready ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);
      cv::imshow("gun_camera_calibration", drawing);
      const int key = cv::waitKey(1) & 0xff;
      if (key == 'q' || key == 27) break;
      if (key == 's') {
        if (!board_found || !pose_ready) {
          fmt::print("sample rejected: board or complete 0x1022 pose missing\n");
          continue;
        }
        const auto q_world_gun = bridge->imu_at(image_time);
        if (!samples.empty()) {
          const double delta_deg =
            samples.back().q_world_gun.angularDistance(q_world_gun) * 180.0 / CV_PI;
          if (delta_deg < 2.0) {
            fmt::print("sample rejected: rotate gun/board by at least 2 deg ({:.2f})\n", delta_deg);
            continue;
          }
        }
        samples.push_back({points, q_world_gun});
        const auto image_path =
          (std::filesystem::path(dataset_path) / fmt::format("{:03}.png", samples.size())).string();
        cv::imwrite(image_path, image);
        std::ofstream pose_file(
          std::filesystem::path(dataset_path) / fmt::format("{:03}.pose.txt", samples.size()));
        pose_file << q_world_gun.w() << ' ' << q_world_gun.x() << ' ' << q_world_gun.y() << ' '
                  << q_world_gun.z() << '\n';
        fmt::print("saved sample {}\n", samples.size());
      }
      if (key == 'c' && calibrate(samples, object_points, image_size, output_path)) break;
    }
  } catch (const std::exception & error) {
    fmt::print(stderr, "calibration failed: {}\n", error.what());
    result = 1;
  }

  executor.cancel();
  if (spin_thread.joinable()) spin_thread.join();
  executor.remove_node(bridge);
  bridge.reset();
  rclcpp::shutdown();
  return result;
}
