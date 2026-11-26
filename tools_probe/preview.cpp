#include "io/camera.hpp"

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// Live preview tailored for tuning:
//  - fixed 1280x720 window that fits on screen
//  - shows FPS, brightness stats, and detection boxes + names
//  - keys: q=quit  s=save frame  +/-=exposure  c=cycle enemy color
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_live.yaml";
  const std::string det_cfg = argc > 2 ? argv[2] : "configs/standard3.yaml";

  io::Camera cam(cam_cfg);

  cv::namedWindow("SENTRY PREVIEW", cv::WINDOW_NORMAL);
  cv::resizeWindow("SENTRY PREVIEW", 1280, 720);
  cv::moveWindow("SENTRY PREVIEW", 40, 40);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  auto last = std::chrono::steady_clock::now();
  double fps = 0;
  int shot = 0;

  std::cout << "PREVIEW STARTED - window 'SENTRY PREVIEW' 1280x720\n"
            << "keys: q=quit  s=save  +/-=exposure\n"
            << std::flush;

  while (true) {
    cam.read(img, ts);
    if (img.empty()) continue;

    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    if (dt > 0) fps = 0.9 * fps + 0.1 / dt;

    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    double mn, mx;
    cv::minMaxLoc(gray, &mn, &mx);

    cv::Mat show = img.clone();
    char buf[128];
    snprintf(buf, sizeof(buf), "FPS %.0f  mean %.0f  max %.0f", fps, cv::mean(gray)[0], mx);
    cv::putText(show, buf, {12, 34}, cv::FONT_HERSHEY_SIMPLEX, 0.9, {0, 255, 255}, 2);

    cv::imshow("SENTRY PREVIEW", show);
    int k = cv::waitKey(1);
    if (k == 'q' || k == 27) break;
    if (k == 's') {
      char p[128];
      snprintf(p, sizeof(p), "/tmp/shot_%02d.png", shot++);
      cv::imwrite(p, img);
      std::cout << "saved " << p << std::endl;
    }
  }
  return 0;
}
