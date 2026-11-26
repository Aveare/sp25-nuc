#include "io/camera.hpp"

#include <fmt/format.h>

#include <chrono>
#include <opencv2/opencv.hpp>

// Measure white-balance drift over a continuous stream.
//
// hikrobot.cpp sets BalanceWhiteAuto = CONTINUOUS, so the camera keeps re-solving
// the white balance while streaming. During a match that means the same physical
// armor can change hue between frames, which breaks any colour test (team colour,
// threshold on a channel, light-bar colour classification).
//
// This prints mean B/G/R every 10 frames so drift is directly visible.
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/calib_cam.yaml";
  io::Camera cam(cfg);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 20; ++i) cam.read(img, ts);

  cv::Scalar first;
  bool have_first = false;

  for (int n = 0; n < 120; ++n) {
    cam.read(img, ts);
    if (img.empty()) continue;
    if (n % 10) continue;

    cv::Scalar m = cv::mean(img);
    if (!have_first) { first = m; have_first = true; }

    fmt::print("frame {:3d}  B={:6.2f} G={:6.2f} R={:6.2f}   "
               "drift B={:+5.2f} G={:+5.2f} R={:+5.2f}   G/R={:.4f}\n",
               n, m[0], m[1], m[2], m[0] - first[0], m[1] - first[1], m[2] - first[2],
               m[1] / std::max(1e-6, m[2]));
  }
  return 0;
}
