#include "io/camera.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/classifier.hpp"

#include <fmt/chrono.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// Dump every stage of the traditional detector on a live frame:
//  - how many binary pixels survive
//  - every candidate lightbar and why it passed/failed geometry
//  - every candidate armor pair, its pattern size, and the classifier output
// This distinguishes "no target in view" from "target rejected by a threshold".
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_test.yaml";
  const std::string det_cfg = argc > 2 ? argv[2] : "configs/standard3.yaml";

  auto yaml = YAML::LoadFile(det_cfg);
  const double threshold = yaml["threshold"].as<double>();
  const double max_angle_err = yaml["max_angle_error"].as<double>() / 57.3;
  const double min_lb_ratio = yaml["min_lightbar_ratio"].as<double>();
  const double max_lb_ratio = yaml["max_lightbar_ratio"].as<double>();
  const double min_lb_len = yaml["min_lightbar_length"].as<double>();
  const double min_armor_ratio = yaml["min_armor_ratio"].as<double>();
  const double max_armor_ratio = yaml["max_armor_ratio"].as<double>();
  const double max_side_ratio = yaml["max_side_ratio"].as<double>();
  const double min_conf = yaml["min_confidence"].as<double>();

  io::Camera cam(cam_cfg);
  auto_aim::Detector detector(det_cfg);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 12; ++i) cam.read(img, ts);

  cv::Mat gray;
  cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  double mn, mx;
  cv::minMaxLoc(gray, &mn, &mx);
  std::cout << "luma: min=" << mn << " max=" << mx << " mean=" << cv::mean(gray)[0] << std::endl;

  // reproduce the stage the detector now uses: per-channel max
  std::vector<cv::Mat> ch(3);
  cv::split(img, ch);
  cv::Mat mxch;
  cv::max(cv::max(ch[0], ch[1]), ch[2], mxch);
  double mmn, mmx;
  cv::minMaxLoc(mxch, &mmn, &mmx);
  std::cout << "max-channel: min=" << mmn << " max=" << mmx << " mean=" << cv::mean(mxch)[0]
            << std::endl;

  cv::Mat binary;
  cv::threshold(mxch, binary, threshold, 255, cv::THRESH_BINARY);
  std::cout << "binary(threshold=" << threshold << ") nonzero=" << cv::countNonZero(binary) << " ("
            << 100.0 * cv::countNonZero(binary) / binary.total() << "%)" << std::endl;

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  std::cout << "contours=" << contours.size() << std::endl;

  int pass = 0, checked = 0;
  for (size_t i = 0; i < contours.size() && checked < 15; ++i) {
    if (cv::contourArea(contours[i]) < 20) continue;
    ++checked;
    auto rr = cv::minAreaRect(contours[i]);
    double w = rr.size.width, h = rr.size.height;
    double len = std::max(w, h), sh = std::max(1.0, std::min(w, h));
    double ratio = len / sh;
    double angle = (len == w) ? rr.angle : rr.angle + 90.0;
    double aerr = std::abs(90.0 - std::abs(angle));
    bool a_ok = aerr * CV_PI / 180 < max_angle_err;
    bool r_ok = ratio > min_lb_ratio && ratio < max_lb_ratio;
    bool l_ok = len > min_lb_len;
    std::cout << "  ct" << i << " area=" << cv::contourArea(contours[i]) << " " << w << "x" << h
              << " ratio=" << ratio << " aerr=" << aerr << "deg"
              << " c=(" << rr.center.x << "," << rr.center.y << ")"
              << " [a:" << a_ok << " r:" << r_ok << " l:" << l_ok << "]" << std::endl;
    if (a_ok && r_ok && l_ok) ++pass;
  }
  std::cout << "lightbar candidates passing geometry: " << pass << std::endl;

  auto armors = detector.detect(img);
  std::cout << "detector.detect() -> " << armors.size() << " armors (min_confidence "
            << min_conf << ")" << std::endl;
  for (const auto & a : armors)
    std::cout << "  " << auto_aim::ARMOR_NAMES[a.name] << " conf=" << a.confidence << std::endl;

  cv::imwrite("/tmp/stage/img.png", img);
  cv::imwrite("/tmp/stage/maxch.png", mxch);
  cv::imwrite("/tmp/stage/binary.png", binary);
  return 0;
}
