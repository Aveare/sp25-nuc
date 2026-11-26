#include "io/camera.hpp"

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// Pure image-quality probe: report brightness statistics for this camera config.
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_test.yaml";
  const std::string out = argc > 2 ? argv[2] : "/tmp/bright";

  io::Camera cam(cam_cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;

  // discard first frames (auto-exposure / streaming warm-up)
  for (int i = 0; i < 15; ++i) cam.read(img, ts);
  if (img.empty()) {
    std::cout << "EMPTY FRAME" << std::endl;
    return 1;
  }

  cv::Mat gray;
  cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  double mn, mx;
  cv::minMaxLoc(gray, &mn, &mx);

  std::vector<cv::Mat> ch(3);
  cv::split(img, ch);
  cv::Mat mxch;
  cv::max(cv::max(ch[0], ch[1]), ch[2], mxch);
  double mmn, mmx;
  cv::minMaxLoc(mxch, &mmn, &mmx);

  cv::Scalar mean_bgr = cv::mean(img);

  std::cout << "size=" << img.cols << "x" << img.rows << "  luma_mean=" << cv::mean(gray)[0]
            << " luma_max=" << mx << "  maxch_mean=" << cv::mean(mxch)[0] << " maxch_max=" << mmx
            << "  B=" << mean_bgr[0] << " G=" << mean_bgr[1] << " R=" << mean_bgr[2] << std::endl;

  cv::imwrite(out + ".png", img);
  return 0;
}
