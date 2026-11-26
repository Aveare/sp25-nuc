#include "io/camera.hpp"
#include "tasks/auto_aim/detector.hpp"

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// Alignment + detection preview.
//   - draws a center crosshair you aim the plate at
//   - draws every detection with its name/confidence
//   - shows brightness so you can tell if it is over/under exposed
//   - keys: q quit, s save, [ ] exposure -/+
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_live.yaml";
  const std::string det_cfg = argc > 2 ? argv[2] : "configs/sim_both.yaml";

  io::Camera cam(cam_cfg);
  auto_aim::Detector detector(det_cfg);

  cv::namedWindow("SENTRY - ALIGN PLATE", cv::WINDOW_NORMAL);
  cv::resizeWindow("SENTRY - ALIGN PLATE", 1280, 720);
  cv::moveWindow("SENTRY - ALIGN PLATE", 40, 40);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  int saved = 0;

  std::cout << "ALIGN THE NUMBER PLATE INSIDE THE GREEN CROSSHAIR\n"
            << "keys: q quit | s save | b save+bin\n"
            << std::flush;

  while (true) {
    cam.read(img, ts);
    if (img.empty()) continue;

    auto armors = detector.detect(img);

    cv::Mat show = img.clone();

    // crosshair
    cv::Point c(show.cols / 2, show.rows / 2);
    cv::line(show, {c.x - 60, c.y}, {c.x - 15, c.y}, {0, 255, 0}, 2);
    cv::line(show, {c.x + 15, c.y}, {c.x + 60, c.y}, {0, 255, 0}, 2);
    cv::line(show, {c.x, c.y - 60}, {c.x, c.y - 15}, {0, 255, 0}, 2);
    cv::line(show, {c.x, c.y + 15}, {c.x, c.y + 60}, {0, 255, 0}, 2);
    cv::circle(show, c, 90, {0, 180, 0}, 1);

    for (const auto & a : armors) {
      std::vector<cv::Point> pts;
      for (const auto & p : a.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      cv::polylines(show, pts, true, {0, 255, 255}, 3);
      cv::putText(
        show, auto_aim::ARMOR_NAMES[a.name] + " " + std::to_string((int)(a.confidence * 100)) + "%",
        pts[0] + cv::Point(0, -8), cv::FONT_HERSHEY_SIMPLEX, 0.9, {0, 255, 255}, 2);
    }

    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    double mn, mx;
    cv::minMaxLoc(gray, &mn, &mx);
    char buf[160];
    snprintf(buf, sizeof(buf), "mean %.0f max %.0f | detections %d", cv::mean(gray)[0], mx,
             (int)armors.size());
    cv::putText(show, buf, {12, 34}, cv::FONT_HERSHEY_SIMPLEX, 0.85,
                armors.empty() ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 0), 2);

    cv::imshow("SENTRY - ALIGN PLATE", show);
    int k = cv::waitKey(1);
    if (k == 'q' || k == 27) break;
    if (k == 's' || k == 'b') {
      char p[96];
      snprintf(p, sizeof(p), "/tmp/align_%02d.png", saved);
      cv::imwrite(p, img);
      std::cout << "saved " << p << std::endl;
      ++saved;
    }
  }
  return 0;
}
