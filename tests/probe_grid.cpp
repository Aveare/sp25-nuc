#include "io/camera.hpp"

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// Measure the printed (non-emissive) armor plate: dump a fine-grained histogram
// plus a coarse brightness grid of the center region so we can pick a threshold
// that separates plate edges from the background.
int main(int argc, char * argv[])
{
  const std::string cam_cfg = argc > 1 ? argv[1] : "configs/cam_live.yaml";

  io::Camera cam(cam_cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 20; ++i) cam.read(img, ts);

  std::vector<cv::Mat> ch(3);
  cv::split(img, ch);
  cv::Mat mxch;
  cv::max(cv::max(ch[0], ch[1]), ch[2], mxch);

  cv::Mat gray;
  cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);

  std::cout << "=== GLOBAL ===\n";
  std::cout << "maxch mean=" << cv::mean(mxch)[0] << "\n";

  // histogram of max-channel
  int hist[32] = {0};
  for (int y = 0; y < mxch.rows; ++y)
    for (int x = 0; x < mxch.cols; ++x) hist[mxch.at<uchar>(y, x) / 8]++;
  std::cout << "maxch histogram (bucket=8):\n";
  for (int i = 0; i < 32; ++i)
    if (hist[i]) std::cout << "  [" << i * 8 << "-" << i * 8 + 7 << "] " << hist[i] << "\n";

  // 16x9 brightness grid over whole frame
  std::cout << "\n=== BRIGHTNESS GRID (maxch mean per cell, 16x9) ===\n";
  int cw = mxch.cols / 16, chh = mxch.rows / 9;
  for (int gy = 0; gy < 9; ++gy) {
    for (int gx = 0; gx < 16; ++gx) {
      cv::Rect r(gx * cw, gy * chh, cw, chh);
      printf("%4d", (int)cv::mean(mxch(r))[0]);
    }
    printf("\n");
  }

  cv::imwrite("/tmp/grid.png", img);
  std::cout << "\nsaved /tmp/grid.png\n";
  return 0;
}
