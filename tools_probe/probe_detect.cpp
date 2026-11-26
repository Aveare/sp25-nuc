#include "io/camera.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/yolo.hpp"

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/standard3.yaml";
  const std::string out_prefix = argc > 2 ? argv[2] : "/tmp/probe";

  io::Camera cam("configs/cam_test.yaml");

  auto_aim::Detector detector(cfg);
  auto_aim::YOLO yolo(cfg);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;

  // warm up
  for (int i = 0; i < 10; ++i) cam.read(img, ts);

  int saved = 0;
  for (int n = 0; n < 40 && saved < 6; ++n) {
    cam.read(img, ts);
    if (img.empty()) continue;

    auto t0 = std::chrono::steady_clock::now();
    auto armors = detector.detect(img);
    auto t1 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    auto yolores = yolo.detect(img);

    std::cout << "[frame " << n << "] size=" << img.cols << "x" << img.rows
              << " traditional=" << armors.size() << " (" << ms << " ms)"
              << " yolo=" << yolores.size() << std::endl;

    for (const auto & a : armors) {
      std::cout << "   armor name=" << auto_aim::ARMOR_NAMES[a.name]
                << " conf=" << a.confidence << " color=" << auto_aim::COLORS[a.color]
                << " type=" << auto_aim::ARMOR_TYPES[a.type] << " cx=" << a.center.x
                << " cy=" << a.center.y << std::endl;
    }
    for (const auto & a : yolores) {
      std::cout << "   yolo  name=" << auto_aim::ARMOR_NAMES[a.name]
                << " conf=" << a.confidence << " cx=" << a.center.x << " cy=" << a.center.y
                << std::endl;
    }

    // draw boxes for visual check
    cv::Mat show = img.clone();
    for (const auto & armor : yolores) {
      std::vector<cv::Point> pts;
      for (const auto & p : armor.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      cv::polylines(show, pts, true, cv::Scalar(0, 255, 255), 3);
      cv::putText(show, auto_aim::ARMOR_NAMES[armor.name],
                  cv::Point(cvRound(armor.points[0].x), cvRound(armor.points[0].y) - 10),
                  cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
    }
    for (const auto & armor : armors) {
      std::vector<cv::Point> pts;
      for (const auto & p : armor.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      cv::polylines(show, pts, true, cv::Scalar(0, 255, 0), 2);
      cv::putText(show, auto_aim::ARMOR_NAMES[armor.name],
                  cv::Point(cvRound(armor.points[0].x), cvRound(armor.points[0].y) + 22),
                  cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
    }

    char raw_path[256];
    snprintf(raw_path, sizeof(raw_path), "%s_raw_%02d.png", out_prefix.c_str(), n);
    cv::imwrite(raw_path, img);

    char draw_path[256];
    snprintf(draw_path, sizeof(draw_path), "%s_draw_%02d.png", out_prefix.c_str(), n);
    cv::imwrite(draw_path, show);

    ++saved;
  }
  std::cout << "saved=" << saved << " prefix=" << out_prefix << std::endl;
  return 0;
}
