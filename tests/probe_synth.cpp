#include "tasks/auto_aim/detector.hpp"

#include <iostream>
#include <opencv2/opencv.hpp>

// Full-chain synthetic test. An armor plate is two VERTICAL light bars (tall,
// narrow) separated by a panel. Detector rule: lightbar.ratio = length/width must
// be in (1.5, 20), so bars must be tall (height >> width), not wide.
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/standard3.yaml";
  auto_aim::Detector detector(cfg);

  cv::Mat img(720, 1280, CV_8UC3, cv::Scalar(8, 8, 8));

  auto draw = [&](int cx, int cy, cv::Scalar bar, const std::string & digit) {
    const int bar_w = 16, bar_h = 120, gap = 66;  // ratio = 120/16 = 7.5  (in range)
    int lx = cx - gap / 2 - bar_w;
    int rx = cx + gap / 2;
    int ty = cy - bar_h / 2;

    // two vertical light bars
    cv::rectangle(img, {lx, ty}, {lx + bar_w - 1, ty + bar_h - 1}, bar, cv::FILLED);
    cv::rectangle(img, {rx, ty}, {rx + bar_w - 1, ty + bar_h - 1}, bar, cv::FILLED);

    // illuminated panel between the bars (armor face)
    cv::rectangle(img, {lx + bar_w, ty}, {rx - 1, ty + bar_h - 1}, cv::Scalar(210, 210, 210),
                  cv::FILLED);

    // dark digit on the panel
    double fs = 1.4;
    int baseline = 0;
    cv::Size s = cv::getTextSize(digit, cv::FONT_HERSHEY_SIMPLEX, fs, 4, &baseline);
    cv::putText(img, digit, {cx - s.width / 2, cy + s.height / 2}, cv::FONT_HERSHEY_SIMPLEX, fs,
                cv::Scalar(20, 20, 20), 4);
  };

  draw(400, 360, cv::Scalar(30, 30, 255), "3");   // red-ish bars
  draw(880, 360, cv::Scalar(255, 60, 30), "5");   // blue-ish bars

  cv::Mat gray;
  cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  double mn, mx;
  cv::minMaxLoc(gray, &mn, &mx);
  std::cout << "synthetic gray min=" << mn << " max=" << mx << std::endl;

  auto armors = detector.detect(img);
  std::cout << "detections = " << armors.size() << std::endl;
  for (const auto & a : armors)
    std::cout << "  name=" << auto_aim::ARMOR_NAMES[a.name] << " conf=" << a.confidence
              << " center=(" << a.center.x << "," << a.center.y << ")"
              << " color=" << auto_aim::COLORS[a.color]
              << " type=" << auto_aim::ARMOR_TYPES[a.type] << std::endl;

  cv::imwrite("/tmp/synth.png", img);
  return 0;
}
