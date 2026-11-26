#include "io/camera.hpp"

#include <fmt/format.h>

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

// Diagnose detection flicker: run the multi-view detector on live frames and log
// WHICH view succeeded on each frame. If the winning view keeps changing, the
// view cache thrashes and GRID OK / SEARCH alternates.
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/calib_cam.yaml";
  const int cols = 10, rows = 7;
  const cv::Size pattern(cols, rows);

  io::Camera cam(cfg);

  struct View { cv::Rect r; float up; };
  std::vector<View> views;
  views.push_back({cv::Rect(0, 0, 1280, 720), 1.0f});
  {
    const int W = 720, H = 460, stepX = 280, stepY = 130;
    for (int y = 0; y + H <= 720; y += stepY)
      for (int x = 0; x + W <= 1280; x += stepX)
        views.push_back({cv::Rect(x, y, W, H), 2.0f});
  }

  auto detect_in = [&](const cv::Mat & frame, int vi, std::vector<cv::Point2f> & centers) {
    const View & v = views[vi];
    cv::Mat crop = frame(v.r), use;
    if (v.up != 1.0f) cv::resize(crop, use, {}, v.up, v.up, cv::INTER_CUBIC);
    else use = crop;
    centers.clear();
    bool ok = cv::findCirclesGrid(use, pattern, centers);
    if (!ok) {
      cv::Mat gray, eq, eq3;
      cv::cvtColor(use, gray, cv::COLOR_BGR2GRAY);
      cv::equalizeHist(gray, eq);
      cv::cvtColor(eq, eq3, cv::COLOR_GRAY2BGR);
      centers.clear();
      ok = cv::findCirclesGrid(eq3, pattern, centers);
    }
    return ok;
  };

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 10; ++i) cam.read(img, ts);

  int hits = 0, last = -1;
  std::vector<int> winners;

  for (int n = 0; n < 60; ++n) {
    cam.read(img, ts);
    if (img.empty()) continue;

    std::vector<cv::Point2f> c;
    int winner = -1;
    for (int vi = 0; vi < (int)views.size(); ++vi) {
      if (detect_in(img, vi, c)) { winner = vi; break; }
    }

    if (winner >= 0) ++hits;
    winners.push_back(winner);

    if (n % 10 == 0 || winner != last) {
      std::cout << fmt::format("frame {:3d}: {}\n", n,
                               winner >= 0 ? fmt::format("OK view {}", winner) : "miss");
    }
    last = winner;
  }

  std::cout << fmt::format("\ndetected {}/60 frames\n", hits);
  // how often did the winning view change?
  int switches = 0;
  for (size_t i = 1; i < winners.size(); ++i)
    if (winners[i] != winners[i - 1]) ++switches;
  std::cout << fmt::format("view switches: {}\n", switches);

  // summary of which views won
  int count[16] = {0};
  for (int w : winners)
    if (w >= 0) ++count[w];
  for (int i = 0; i < (int)views.size(); ++i)
    if (count[i]) std::cout << fmt::format("  view {}: {}\n", i, count[i]);

  return 0;
}
