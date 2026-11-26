#include <yaml-cpp/yaml.h>

#include <iostream>
#include <opencv2/opencv.hpp>

// Stage-by-stage diagnosis of the traditional armor detector:
// gray -> threshold -> contours -> minAreaRect lightbar geometry -> pair -> armor.
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/standard3.yaml";
  auto yaml = YAML::LoadFile(cfg);

  double threshold = yaml["threshold"].as<double>();
  double max_angle_error = yaml["max_angle_error"].as<double>() / 57.3;
  double min_lb_ratio = yaml["min_lightbar_ratio"].as<double>();
  double max_lb_ratio = yaml["max_lightbar_ratio"].as<double>();
  double min_lb_len = yaml["min_lightbar_length"].as<double>();
  double min_armor_ratio = yaml["min_armor_ratio"].as<double>();
  double max_armor_ratio = yaml["max_armor_ratio"].as<double>();
  double max_side_ratio = yaml["max_side_ratio"].as<double>();
  double max_rect_err = yaml["max_rectangular_error"].as<double>() / 57.3;

  std::cout << "threshold=" << threshold << " angle_err<" << max_angle_error * 57.3
            << "deg lb_ratio=(" << min_lb_ratio << "," << max_lb_ratio << ")"
            << " lb_len>" << min_lb_len << " armor_ratio=(" << min_armor_ratio << ","
            << max_armor_ratio << ") side<" << max_side_ratio << " rect_err<"
            << max_rect_err * 57.3 << "deg" << std::endl;

  cv::Mat img(720, 1280, CV_8UC3, cv::Scalar(5, 5, 5));
  int bar_w = 14, bar_h = 100, gap = 62;
  int cx = 420, cy = 360;
  int lx = cx - gap / 2 - bar_w, rx = cx + gap / 2, ty = cy - bar_h / 2;
  cv::rectangle(img, {lx, ty}, {lx + bar_w - 1, ty + bar_h - 1}, cv::Scalar(30, 30, 255), -1);
  cv::rectangle(img, {rx, ty}, {rx + bar_w - 1, ty + bar_h - 1}, cv::Scalar(30, 30, 255), -1);
  cv::rectangle(img, {lx + bar_w, ty}, {rx - 1, ty + bar_h - 1}, cv::Scalar(120, 120, 120), -1);

  cv::Mat gray; cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  double gmin,gmax; cv::minMaxLoc(gray,&gmin,&gmax);
  std::cout << "gray min=" << gmin << " max=" << gmax << std::endl;
  cv::Mat binary;
  std::vector<cv::Mat> ch; cv::split(img, ch);
  cv::Mat maxch; cv::max(cv::max(ch[0], ch[1]), ch[2], maxch);
  cv::Mat gray_max; cv::cvtColor(maxch, gray_max, cv::COLOR_GRAY2BGR);
  cv::cvtColor(gray_max, gray_max, cv::COLOR_BGR2GRAY);
  cv::threshold(gray, binary, threshold, 255, cv::THRESH_BINARY);
  cv::Mat binary_max; cv::threshold(maxch, binary_max, threshold, 255, cv::THRESH_BINARY);
  std::cout << "binary(luma) nonzero=" << cv::countNonZero(binary) << "  binary(max-channel) nonzero=" << cv::countNonZero(binary_max) << std::endl;
  binary = binary_max;
  std::cout << "binary nonzero px = " << cv::countNonZero(binary) << std::endl;

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  std::cout << "contours = " << contours.size() << std::endl;

  for (size_t i = 0; i < contours.size(); ++i) {
    auto rect = cv::minAreaRect(contours[i]);
    double w = rect.size.width, h = rect.size.height;
    double len = std::max(w, h);
    double ratio = len / std::max(1.0, std::min(w, h));
    double angle = rect.angle;
    double angle_err = std::abs(angle);
    bool ok_angle = angle_err < max_angle_error * 57.3;
    bool ok_ratio = ratio > min_lb_ratio && ratio < max_lb_ratio;
    bool ok_len = len > min_lb_len;
    std::cout << "  contour " << i << " area=" << cv::contourArea(contours[i]) << " size=" << w
              << "x" << h << " ratio=" << ratio << " angle=" << angle << " (err " << angle_err
              << ") center=(" << rect.center.x << "," << rect.center.y << ")"
              << " -> angle_ok=" << ok_angle << " ratio_ok=" << ok_ratio << " len_ok=" << ok_len
              << (ok_angle && ok_ratio && ok_len ? "  [LIGHTBAR PASS]" : "") << std::endl;
  }
  return 0;
}
