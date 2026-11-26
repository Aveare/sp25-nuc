#include <fmt/core.h>
#include <fmt/ranges.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <opencv2/opencv.hpp>

// Headless camera intrinsics calibration.
//
// The stock calibration/calibrate_camera.cpp calls cv::waitKey(0) after every
// image to let a human eyeball the detected grid. That makes it impossible to run
// over ssh / in a script, and it also aborts the whole run when auto-detection
// misses a single frame in interactive mode.
//
// This tool is identical in maths (same board, same CALIB_FIX_K3, same 100-iter
// TermCriteria) but:
//   - no GUI at all
//   - failed images are skipped and reported instead of blocking
//   - prints per-image reprojection error so bad frames can be dropped
//
// usage: calibrate_headless <config> <image_folder> [out_yaml]
int main(int argc, char * argv[])
{
  const std::string config_path = argc > 1 ? argv[1] : "configs/calibration.yaml";
  const std::string input_folder = argc > 2 ? argv[2] : "assets/img_calib";
  const std::string out_yaml = argc > 3 ? argv[3] : "/tmp/camera_intrinsics.yaml";

  auto yaml = YAML::LoadFile(config_path);
  const int cols = yaml["pattern_cols"].as<int>();
  const int rows = yaml["pattern_rows"].as<int>();
  const float dist = yaml["center_distance_mm"].as<double>();
  const cv::Size pattern_size(cols, rows);

  std::vector<cv::Point3f> centers_3d;
  for (int i = 0; i < pattern_size.height; i++)
    for (int j = 0; j < pattern_size.width; j++)
      centers_3d.push_back({j * dist, i * dist, 0});

  cv::Size img_size;
  std::vector<std::vector<cv::Point3f>> obj_points;
  std::vector<std::vector<cv::Point2f>> img_points;
  std::vector<std::string> used, skipped;

  // Read sorted *.jpg in the folder instead of assuming 1..N with no gaps, so that
  // removing bad frames does not break the run.
  std::vector<std::string> files;
  for (auto & e : std::filesystem::directory_iterator(input_folder)) {
    if (!e.is_regular_file()) continue;
    auto ext = e.path().extension().string();
    if (ext == ".jpg" || ext == ".png") files.push_back(e.path().string());
  }
  std::sort(files.begin(), files.end(), [](const std::string & a, const std::string & b) {
    auto num = [](const std::string & s) {
      auto stem = std::filesystem::path(s).stem().string();
      try { return std::stoi(stem); } catch (...) { return 0; }
    };
    return num(a) < num(b);
  });

  for (auto & path : files) {
    auto img = cv::imread(path);
    if (img.empty()) continue;
    img_size = img.size();

    std::vector<cv::Point2f> centers;
    auto detect_grid = [&]() {
      if (cv::findCirclesGrid(img, pattern_size, centers, cv::CALIB_CB_SYMMETRIC_GRID)) return true;
      cv::Mat gray, enhanced;
      cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
      cv::createCLAHE(2.0, cv::Size(8, 8))->apply(gray, enhanced);
      cv::SimpleBlobDetector::Params params;
      params.minThreshold = 5; params.maxThreshold = 250; params.thresholdStep = 10;
      params.filterByArea = true; params.minArea = 12; params.maxArea = 20000;
      params.filterByCircularity = false;
      params.filterByConvexity = true; params.minConvexity = 0.75;
      params.filterByInertia = true; params.minInertiaRatio = 0.1;
      auto detector = cv::SimpleBlobDetector::create(params);
      for (double scale : {1.0, 1.5, 2.0}) {
        cv::Mat enlarged;
        cv::resize(enhanced, enlarged, {}, scale, scale, cv::INTER_CUBIC);
        centers.clear();
        if (cv::findCirclesGrid(enlarged, pattern_size, centers,
            cv::CALIB_CB_SYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING, detector)) {
          for (auto &point : centers) point *= 1.0 / scale;
          return true;
        }
      }
      return false;
    };
    if (!detect_grid()) {
      skipped.push_back(std::filesystem::path(path).stem().string());
      continue;
    }
    img_points.push_back(centers);
    obj_points.push_back(centers_3d);
    used.push_back(std::filesystem::path(path).stem().string());
  }

  fmt::print("board {}x{}  spacing {}mm  frame {}x{}\n", cols, rows, dist, img_size.width,
             img_size.height);
  fmt::print("used {} images, skipped {} ({})\n", used.size(), skipped.size(),
             fmt::join(skipped, ","));

  int n = (int)obj_points.size();
  if (n < 3) {
    fmt::print("ERROR: need at least 3 usable images, got {}\n", n);
    return 1;
  }

  // iterative outlier rejection: calibrate, measure per-image error, drop the
  // worst frames, repeat. Keeps the calibration from being dragged by one bad pose.
  std::vector<bool> keep(n, true);
  cv::Mat camera_matrix, distort;
  double final_err = 0;

  for (int iter = 0; iter < 4; ++iter) {
    std::vector<std::vector<cv::Point3f>> obj_use;
    std::vector<std::vector<cv::Point2f>> img_use;
    std::vector<int> idx;
    for (int i = 0; i < n; ++i)
      if (keep[i]) { obj_use.push_back(obj_points[i]); img_use.push_back(img_points[i]); idx.push_back(i); }

    if (obj_use.size() < 3) break;

    std::vector<cv::Mat> rvecs, tvecs;
    auto criteria = cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100,
                                     DBL_EPSILON);
    cv::calibrateCamera(obj_use, img_use, img_size, camera_matrix, distort, rvecs, tvecs,
                        cv::CALIB_FIX_K3, criteria);

    // per-image RMS error
    std::vector<std::pair<double, int>> errs;
    for (size_t k = 0; k < obj_use.size(); ++k) {
      std::vector<cv::Point2f> proj;
      cv::projectPoints(obj_use[k], rvecs[k], tvecs[k], camera_matrix, distort, proj);
      double sum = 0;
      for (size_t j = 0; j < proj.size(); ++j) sum += cv::norm(img_use[k][j] - proj[j]);
      errs.push_back({sum / proj.size(), idx[k]});
    }
    std::vector<double> only;
    for (auto & e : errs) only.push_back(e.first);
    std::sort(only.begin(), only.end());
    final_err = only[only.size() / 2];

    fmt::print("\niter {} ({} imgs): mean={:.4f} median={:.4f} max={:.4f} px\n", iter,
               obj_use.size(),
               std::accumulate(only.begin(), only.end(), 0.0) / only.size(), final_err,
               only.back());
    for (auto & e : errs) fmt::print("   img {:>3}  err={:.4f}\n", used[e.second], e.first);

    // drop images worse than 2x the median (only if we can still keep >= 5)
    double cut = std::max(1.0, final_err * 2.0);
    int dropped = 0;
    for (auto & e : errs)
      if (e.first > cut && obj_use.size() - dropped > 5) {
        keep[e.second] = false;
        ++dropped;
      }
    if (dropped == 0) break;
    fmt::print("   dropped {} outlier(s) > {:.3f}px\n", dropped, cut);
  }

  YAML::Emitter result;
  std::vector<double> cm(camera_matrix.begin<double>(), camera_matrix.end<double>());
  std::vector<double> dc(distort.begin<double>(), distort.end<double>());
  result << YAML::BeginMap;
  result << YAML::Comment(fmt::format("reprojection error: {:.4f}px", final_err));
  result << YAML::Key << "camera_matrix" << YAML::Value << YAML::Flow << cm;
  result << YAML::Key << "distort_coeffs" << YAML::Value << YAML::Flow << dc;
  result << YAML::Newline << YAML::EndMap;

  std::ofstream f(out_yaml);
  f << result.c_str();
  f.close();

  fmt::print("\n{}\n", result.c_str());
  fmt::print("written to {}\n", out_yaml);

  fmt::print("\nverdict: ");
  if (final_err < 0.3) fmt::print("EXCELLENT (<0.3px)\n");
  else if (final_err < 0.5) fmt::print("GOOD (<0.5px)\n");
  else if (final_err < 1.0) fmt::print("USABLE (<1.0px) -- more angles recommended\n");
  else fmt::print("POOR (>1.0px) -- recapture with wider angle coverage\n");

  return 0;
}
