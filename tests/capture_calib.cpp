#include "io/camera.hpp"

#include <fmt/format.h>

#include <chrono>
#include <filesystem>
#include <iostream>
#include <opencv2/opencv.hpp>

// Calibration image capture WITHOUT the CBoard/IMU dependency.
//
// The stock calibration/capture.cpp constructs io::CBoard, which blocks until IMU
// frames arrive over can0. On a bench setup with no CAN interface that never
// happens, so capture can never start. Camera intrinsics do not need IMU at all,
// so this tool captures circle-grid images only.
//
// Output layout matches what calibrate_camera expects: <folder>/1.jpg, 2.jpg, ...
//
// keys: s = save (only when the grid is found)  |  q = quit
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/calibration.yaml";
  const std::string out = argc > 2 ? argv[2] : "assets/img_with_q";
  const int cols = argc > 3 ? std::stoi(argv[3]) : 10;
  const int rows = argc > 4 ? std::stoi(argv[4]) : 7;

  std::filesystem::create_directories(out);

  io::Camera cam(cfg);
  const cv::Size pattern(cols, rows);

  cv::namedWindow("CAPTURE - s save / q quit", cv::WINDOW_NORMAL);
  cv::resizeWindow("CAPTURE - s save / q quit", 1280, 720);
  cv::moveWindow("CAPTURE - s save / q quit", 40, 40);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  int saved = 0;

  std::cout << "CAPTURE READY  grid " << cols << "x" << rows << "\n"
            << "  s = save (only when GRID FOUND)\n"
            << "  q = quit\n"
            << std::flush;

  while (true) {
    cam.read(img, ts);
    if (img.empty()) continue;

    std::vector<cv::Point2f> centers;
    bool ok = cv::findCirclesGrid(img, pattern, centers);

    cv::Mat show = img.clone();
    if (ok) cv::drawChessboardCorners(show, pattern, centers, ok);
    cv::putText(
      show, ok ? fmt::format("GRID FOUND  saved={}", saved) : fmt::format("NO GRID  saved={}", saved),
      {12, 34}, cv::FONT_HERSHEY_SIMPLEX, 0.9, ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255),
      2);

    cv::imshow("CAPTURE - s save / q quit", show);
    const int k = cv::waitKey(1);
    if (k == 'q' || k == 27) break;
    if (k == 's') {
      if (!ok) {
        std::cout << "  rejected: grid not found in this frame" << std::endl;
        continue;
      }
      ++saved;
      auto p = fmt::format("{}/{}.jpg", out, saved);
      cv::imwrite(p, img);
      std::cout << "  saved " << p << std::endl;
    }
  }

  std::cout << "total saved = " << saved << " -> " << out << std::endl;
  return 0;
}
