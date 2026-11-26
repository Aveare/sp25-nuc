#include "tasks/auto_aim/detector.hpp"

#include <iostream>
#include <opencv2/opencv.hpp>

// Offline sanity check: synthesize an armor plate (two vertical light bars with a
// bright panel between them, dark digit) and confirm detector+classifier produce
// a detection. Proves the pipeline is healthy so that "0 detections" on the live
// camera means "no target in view", not "broken algorithm".
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/standard3.yaml";
  const std::string out = argc > 2 ? argv[2] : "/tmp/synth";

  auto_aim::Detector detector(cfg);

  cv::Mat img(720, 1280, CV_8UC3, cv::Scalar(10, 10, 10));

  auto draw_armor = [&](int cx, int cy, int bar_w, int bar_h, int gap, cv::Scalar color,
                        const std::string & digit) {
    int lx = cx - gap / 2 - bar_w;
    int rx = cx + gap / 2;
    int ty = cy - bar_h / 2;
    cv::rectangle(img, {lx, ty}, {lx + bar_w, ty + bar_h}, color, -1);
    cv::rectangle(img, {rx, ty}, {rx + bar_w, ty + bar_h}, color, -1);
    // panel between bars
    cv::rectangle(img, {lx + bar_w, ty}, {rx, ty + bar_h}, cv::Scalar(45, 45, 45), -1);
    if (!digit.empty())
      cv::putText(img, digit, {cx - 12, cy + 12}, cv::FONT_HERSHEY_SIMPLEX, 1.0,
                  cv::Scalar(240, 240, 240), 2);
  };

  draw_armor(400, 360, 12, 110, 60, cv::Scalar(230, 60, 60), "3");
  draw_armor(800, 360, 10, 90, 48, cv::Scalar(60, 60, 230), "5");

  auto armors = detector.detect(img);
  std::cout << "synthetic detections = " << armors.size() << std::endl;
  for (const auto & a : armors)
    std::cout << "  " << auto_aim::ARMOR_NAMES[a.name] << " conf=" << a.confidence
              << " center=(" << a.center.x << "," << a.center.y << ")"
              << " color=" << auto_aim::COLORS[a.color]
              << " type=" << auto_aim::ARMOR_TYPES[a.type] << std::endl;

  cv::imwrite(out + ".png", img);
  return 0;
}
