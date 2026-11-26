#include "io/camera.hpp"

#include <fmt/format.h>

#include <chrono>
#include <opencv2/opencv.hpp>

// Find WHY findCirclesGrid flips between success and failure:
// dump the blob statistics it depends on (circle count, diameter estimate,
// contrast) for a run of live frames.
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/calib_cam.yaml";
  io::Camera cam(cfg);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 10; ++i) cam.read(img, ts);

  int saved = 0;
  for (int n = 0; n < 40 && saved < 8; ++n) {
    cam.read(img, ts);
    if (img.empty()) continue;

    std::vector<cv::Point2f> c;
    bool ok = cv::findCirclesGrid(img, cv::Size(10, 7), c);

    // blob-level stats
    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    cv::Mat th;
    cv::threshold(gray, th, 0, 255, cv::THRESH_BINARY_INV + cv::THRESH_OTSU);
    std::vector<std::vector<cv::Point>> cts;
    cv::findContours(th, cts, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    int rounds = 0;
    double dsum = 0;
    for (auto & cc : cts) {
      double a = cv::contourArea(cc);
      if (a < 50 || a > 5000) continue;
      cv::Rect r = cv::boundingRect(cc);
      double ar = (double)r.width / std::max(1, r.height);
      if (ar < 0.6 || ar > 1.7) continue;
      if (a / (double)(r.width * r.height) < 0.5) continue;
      ++rounds;
      dsum += (r.width + r.height) / 2.0;
    }

    double mn, mx;
    cv::minMaxLoc(gray, &mn, &mx);
    cv::Scalar mean, sd;
    cv::meanStdDev(gray, mean, sd);

    fmt::print("f{:3d} {}  blobs={:<3d} avgD={:<5.1f} mean={:<5.1f} std={:<5.1f} max={:.0f}\n", n,
               ok ? "OK  " : "MISS", rounds, rounds ? dsum / rounds : 0.0, mean[0], sd[0], mx);

    if (n < 8) {
      cv::imwrite(fmt::format("/tmp/flick/f{:02d}.png", n), img);
      ++saved;
    }
  }
  return 0;
}
