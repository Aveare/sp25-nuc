#include "io/camera.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/yolo.hpp"

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// argc:
//   1 = camera config (camera_name/exposure_ms/gain/vid_pid)
//   2 = detection config (standard3.yaml style)
//   3 = output prefix
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_test.yaml";
  const std::string det_cfg = argc > 2 ? argv[2] : "configs/standard3.yaml";
  const std::string out_prefix = argc > 3 ? argv[3] : "/tmp/probe";

  io::Camera cam(cam_cfg);

  auto_aim::Detector detector(det_cfg);
  auto_aim::YOLO yolo(det_cfg);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 10; ++i) cam.read(img, ts);

  int saved = 0;
  for (int n = 0; n < 40 && saved < 4; ++n) {
    cam.read(img, ts);
    if (img.empty()) continue;

    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    double mean_v = cv::mean(gray)[0];
    double max_v = 0;
    cv::minMaxLoc(gray, nullptr, &max_v);
    cv::Scalar mean_bgr = cv::mean(img);

    auto t0 = std::chrono::steady_clock::now();
    auto armors = detector.detect(img);
    auto t1 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    auto yolores = yolo.detect(img);

    std::cout << "[frame " << n << "] " << img.cols << "x" << img.rows << " mean=" << mean_v
              << " max=" << max_v << " meanBGR=(" << mean_bgr[0] << "," << mean_bgr[1] << ","
              << mean_bgr[2] << ")"
              << " trad=" << armors.size() << " (" << ms << "ms)"
              << " yolo=" << yolores.size() << std::endl;

    for (const auto & a : armors)
      std::cout << "   T " << auto_aim::ARMOR_NAMES[a.name] << " conf=" << a.confidence << " c=("
                << a.center.x << "," << a.center.y << ")" << std::endl;
    for (const auto & a : yolores)
      std::cout << "   Y " << auto_aim::ARMOR_NAMES[a.name] << " conf=" << a.confidence << " c=("
                << a.center.x << "," << a.center.y << ")" << std::endl;

    cv::Mat show = img.clone();
    for (const auto & a : yolores) {
      std::vector<cv::Point> pts;
      for (const auto & p : a.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      cv::polylines(show, pts, true, cv::Scalar(0, 255, 255), 3);
      cv::putText(show, auto_aim::ARMOR_NAMES[a.name], pts[0], cv::FONT_HERSHEY_SIMPLEX, 0.9,
                  cv::Scalar(0, 255, 255), 2);
    }
    for (const auto & a : armors) {
      std::vector<cv::Point> pts;
      for (const auto & p : a.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      cv::polylines(show, pts, true, cv::Scalar(0, 255, 0), 2);
      cv::putText(show, auto_aim::ARMOR_NAMES[a.name], pts[0], cv::FONT_HERSHEY_SIMPLEX, 0.8,
                  cv::Scalar(0, 255, 0), 2);
    }

    char path[512];
    snprintf(path, sizeof(path), "%s_raw_%02d.png", out_prefix.c_str(), saved);
    cv::imwrite(path, img);
    snprintf(path, sizeof(path), "%s_draw_%02d.png", out_prefix.c_str(), saved);
    cv::imwrite(path, show);
    ++saved;
  }
  std::cout << "saved=" << saved << " prefix=" << out_prefix << std::endl;
  return 0;
}
