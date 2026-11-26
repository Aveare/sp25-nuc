#include "io/camera.hpp"

#include <yaml-cpp/yaml.h>

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// Step-by-step dump of the traditional detector on a LIVE frame.
// Prints the exact reason each candidate is rejected, for the frame in view.
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_live.yaml";
  const std::string det_cfg = argc > 2 ? argv[2] : "configs/standard3.yaml";

  auto y = YAML::LoadFile(det_cfg);
  const double threshold = y["threshold"].as<double>();
  const double max_ang = y["max_angle_error"].as<double>() / 57.3;
  const double min_lr = y["min_lightbar_ratio"].as<double>();
  const double max_lr = y["max_lightbar_ratio"].as<double>();
  const double min_ll = y["min_lightbar_length"].as<double>();
  const double min_ar = y["min_armor_ratio"].as<double>();
  const double max_ar = y["max_armor_ratio"].as<double>();
  const double max_sr = y["max_side_ratio"].as<double>();
  const double max_re = y["max_rectangular_error"].as<double>() / 57.3;

  io::Camera cam(cam_cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 20; ++i) cam.read(img, ts);

  // detector's gray: per-channel max (after our patch)
  std::vector<cv::Mat> ch(3);
  cv::split(img, ch);
  cv::Mat mxch;
  cv::max(cv::max(ch[0], ch[1]), ch[2], mxch);

  double mn, mx;
  cv::minMaxLoc(mxch, &mn, &mx);
  std::cout << "=== IMAGE ===\n";
  std::cout << "max-channel  min=" << mn << " max=" << mx << " mean=" << cv::mean(mxch)[0] << "\n";
  std::cout << "threshold=" << threshold << "\n";

  cv::Mat bin;
  cv::threshold(mxch, bin, threshold, 255, cv::THRESH_BINARY);
  int nz = cv::countNonZero(bin);
  std::cout << "binary nonzero=" << nz << " (" << 100.0 * nz / bin.total() << "%)\n\n";

  std::vector<std::vector<cv::Point>> cts;
  cv::findContours(bin, cts, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

  std::cout << "=== LIGHTBAR CANDIDATES ===\n";
  int lid = 0, passed = 0;
  for (auto & c : cts) {
    double area = cv::contourArea(c);
    if (area < 20) continue;
    auto rr = cv::minAreaRect(c);
    double w = rr.size.width, h = rr.size.height;
    double len = std::max(w, h), shor = std::max(1.0, std::min(w, h));
    double ratio = len / shor;
    double ang = std::atan2(h, 0);  // placeholder
    // detector uses NormalizedAngle; approximate with minAreaRect angle
    double a = rr.angle;
    if (w > h) a -= 90;
    double aerr = std::abs(a);
    bool a_ok = aerr < max_ang * 57.3;
    bool r_ok = ratio > min_lr && ratio < max_lr;
    bool l_ok = len > min_ll;
    std::cout << "  #" << lid++ << " area=" << (int)area << " " << (int)w << "x" << (int)h
              << " ratio=" << ratio << " angErr=" << aerr << "deg"
              << " c=(" << (int)rr.center.x << "," << (int)rr.center.y << ")"
              << (a_ok && r_ok && l_ok ? "  [PASS]" : "");
    if (!(a_ok && r_ok && l_ok)) {
      std::cout << "  FAIL:";
      if (!a_ok) std::cout << " angle";
      if (!r_ok) std::cout << " ratio";
      if (!l_ok) std::cout << " length";
    }
    std::cout << "\n";
    if (a_ok && r_ok && l_ok) ++passed;
  }
  std::cout << "lightbars passing geometry: " << passed << "\n\n";

  cv::imwrite("/tmp/dbg/img.png", img);
  cv::imwrite("/tmp/dbg/maxch.png", mxch);
  cv::imwrite("/tmp/dbg/bin.png", bin);
  std::cout << "saved /tmp/dbg/{img,maxch,bin}.png\n";
  return 0;
}
