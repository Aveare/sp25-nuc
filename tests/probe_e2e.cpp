#include "io/camera.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/img_tools.hpp"

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// End-to-end replication of standard.cpp's pipeline (minus CBoard / Aimer),
// so we can see exactly how many targets survive each stage.
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_live.yaml";
  const std::string cfg = argc > 2 ? argv[2] : "configs/sim_both.yaml";
  const std::string out = argc > 3 ? argv[3] : "/tmp/e2e";

  io::Camera cam(cam_cfg);
  auto_aim::YOLO yolo(cfg, false);
  auto_aim::Solver solver(cfg);
  auto_aim::Tracker tracker(cfg, solver);

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  for (int i = 0; i < 15; ++i) cam.read(img, t);

  int saved = 0;
  for (int n = 0; n < 30 && saved < 6; ++n) {
    cam.read(img, t);
    if (img.empty()) continue;

    auto armors = yolo.detect(img);
    std::size_t n_armor = armors.size();

    auto targets = tracker.track(armors, t, false);

    std::cout << "[f" << n << "] yolo=" << n_armor << " targets=" << targets.size();
    for (auto & a : armors)
      std::cout << "  {Y " << auto_aim::ARMOR_NAMES[a.name] << " " << (int)(a.confidence * 100)
                << "% c=(" << (int)a.center.x << "," << (int)a.center.y << ")}";
    for (auto & tg : targets)
      std::cout << "  {TGT " << auto_aim::ARMOR_NAMES[tg.name] << "}";
    std::cout << std::endl;

    cv::Mat show = img.clone();
    for (auto & a : armors) {
      std::vector<cv::Point> pts;
      for (auto & p : a.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      cv::polylines(show, pts, true, {0, 255, 255}, 3);
      cv::putText(show, auto_aim::ARMOR_NAMES[a.name], pts[0] + cv::Point(0, -8),
                  cv::FONT_HERSHEY_SIMPLEX, 0.9, {0, 255, 255}, 2);
    }
    cv::Point c(show.cols / 2, show.rows / 2);
    cv::circle(show, c, 8, {0, 255, 0}, 2);

    char p[128];
    snprintf(p, sizeof(p), "%s_%02d.png", out.c_str(), saved);
    cv::imwrite(p, show);
    ++saved;
  }
  std::cout << "saved=" << saved << std::endl;
  return 0;
}
