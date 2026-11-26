#include "io/camera.hpp"

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// Live circle-grid detection check.
// Shows the camera preview with detected grid corners drawn, and reports how many
// points were found. Use this to confirm the calibration board is fully visible
// and sharp before running capture/calibrate_camera.
//
// keys: q quit | s save current frame | [ ] exposure -/+
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_live.yaml";
  const int cols = argc > 2 ? std::stoi(argv[2]) : 10;
  const int rows = argc > 3 ? std::stoi(argv[3]) : 7;

  io::Camera cam(cam_cfg);
  cv::Size pattern_size(cols, rows);

  cv::namedWindow("CALIB BOARD CHECK", cv::WINDOW_NORMAL);
  cv::resizeWindow("CALIB BOARD CHECK", 1280, 720);
  cv::moveWindow("CALIB BOARD CHECK", 40, 40);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  int saved = 0;

  std::cout << "CIRCLE GRID " << cols << "x" << rows
            << "  |  keys: q quit, s save, [/] exposure\n"
            << std::flush;

  while (true) {
    cam.read(img, ts);
    if (img.empty()) continue;

    std::vector<cv::Point2f> centers;
    bool ok = cv::findCirclesGrid(
      img, pattern_size, centers, cv::CALIB_CB_SYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING);

    cv::Mat show = img.clone();
    if (ok) {
      cv::drawChessboardCorners(show, pattern_size, centers, ok);
      cv::putText(show, "GRID FOUND " + std::to_string(centers.size()), {12, 34},
                  cv::FONT_HERSHEY_SIMPLEX, 0.9, {0, 255, 0}, 2);
    } else {
      cv::putText(show, "NO GRID", {12, 34}, cv::FONT_HERSHEY_SIMPLEX, 0.9, {0, 0, 255}, 2);
    }

    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    char buf[96];
    snprintf(buf, sizeof(buf), "mean %.0f", cv::mean(gray)[0]);
    cv::putText(show, buf, {12, 66}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);

    cv::imshow("CALIB BOARD CHECK", show);
    int k = cv::waitKey(1);
    if (k == 'q' || k == 27) break;
    if (k == 's') {
      char p[96];
      snprintf(p, sizeof(p), "/tmp/board_%02d.png", saved++);
      cv::imwrite(p, img);
      std::cout << "saved " << p << std::endl;
    }
  }
  return 0;
}
