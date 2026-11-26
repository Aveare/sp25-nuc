#include "io/camera.hpp"

#include <fmt/format.h>

#include <chrono>
#include <filesystem>
#include <iostream>
#include <opencv2/opencv.hpp>

// Calibration capture that is STABLE and position-independent.
//
// The previous version fitted a lattice from a centre point using PCA axes. That
// is fragile: as the board drifts off-centre the lattice origin/axes jump, so the
// "GRID OK" state flickers and saving becomes impossible except at one sweet spot.
//
// This version instead relies on cv::findCirclesGrid (the same detector
// calibrate_camera uses) but tries it on several views, and once a view locks it
// keeps using that view, which removes the flicker:
//
//   view 0: whole frame
//   view 1..9: sliding crops covering the frame, each upscaled 2x
//
// A frame is accepted if ANY view finds the full grid. The chosen view is cached
// and preferred on the next frame, so detection stays locked while you move.
//
// keys: s save (locked only) | q quit | r reset view cache
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/calib_cam.yaml";
  const std::string out = argc > 2 ? argv[2] : "assets/img_calib";
  const int cols = argc > 3 ? std::stoi(argv[3]) : 10;
  const int rows = argc > 4 ? std::stoi(argv[4]) : 7;

  std::filesystem::create_directories(out);

  io::Camera cam(cfg);
  const cv::Size pattern(cols, rows);

  // Large readable window. resizeWindow before the first imshow is often ignored
  // by this WM, so we create it, show once, then resize and move.
  cv::namedWindow("CAPTURE", cv::WINDOW_NORMAL);
  cv::imshow("CAPTURE", cv::Mat(540, 960, CV_8UC3, cv::Scalar(30, 30, 30)));
  cv::resizeWindow("CAPTURE", 960, 540);
  cv::moveWindow("CAPTURE", 20, 20);

  // candidate views: (rect, upscale). rect in source pixels.
  struct View {
    cv::Rect r;
    float up;
  };
  std::vector<View> views;
  for (float up : {1.0f, 2.0f}) {
    if (up == 1.0f) {
      views.push_back({cv::Rect(0, 0, 1280, 720), 1.0f});
      continue;
    }
    // sliding windows at 2x: 3x3 grid of 640x400 crops with overlap
    const int W = 720, H = 460, stepX = 280, stepY = 130;
    for (int y = 0; y + H <= 720; y += stepY)
      for (int x = 0; x + W <= 1280; x += stepX)
        views.push_back({cv::Rect(x, y, W, H), up});
  }

  int last_good = -1;
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  int saved = 0;

  auto detect_in = [&](const cv::Mat & frame, int vi, std::vector<cv::Point2f> & centers) -> bool {
    const View & v = views[vi];
    cv::Mat crop = frame(v.r);
    cv::Mat use;
    if (v.up != 1.0f)
      cv::resize(crop, use, {}, v.up, v.up, cv::INTER_CUBIC);
    else
      use = crop;

    centers.clear();
    bool ok = cv::findCirclesGrid(use, pattern, centers);
    if (!ok) {
      // one retry with histogram equalisation, helps under uneven lighting
      cv::Mat gray, eq;
      cv::cvtColor(use, gray, cv::COLOR_BGR2GRAY);
      cv::equalizeHist(gray, eq);
      cv::Mat eq3;
      cv::cvtColor(eq, eq3, cv::COLOR_GRAY2BGR);
      centers.clear();
      ok = cv::findCirclesGrid(eq3, pattern, centers);
      if (!ok) return false;
    }
    // map back to full-frame coordinates
    for (auto & p : centers) {
      p = p / v.up + cv::Point2f((float)v.r.x, (float)v.r.y);
    }
    return true;
  };

  std::cout << "CAPTURE ready: " << views.size() << " search views, grid " << cols << "x" << rows
            << "\n  s=save  q=quit\n" << std::flush;

  while (true) {
    cam.read(img, ts);
    if (img.empty()) continue;

    std::vector<cv::Point2f> centers;
    int used_view = -1;

    // 1) try the view that worked last frame (keeps detection locked, no flicker)
    if (last_good >= 0 && detect_in(img, last_good, centers)) {
      used_view = last_good;
    } else {
      // 2) scan all views, prefer whole-frame first
      for (int vi = 0; vi < (int)views.size(); ++vi) {
        if (detect_in(img, vi, centers)) {
          used_view = vi;
          break;
        }
      }
    }
    if (used_view >= 0) last_good = used_view;

    const bool ok = used_view >= 0;
    cv::Mat vis = img.clone();
    if (ok) {
      cv::drawChessboardCorners(vis, pattern, centers, true);
      const auto & v = views[used_view];
      cv::rectangle(vis, v.r, {0, 180, 255}, 1);
    }

    cv::putText(vis,
                ok ? fmt::format("GRID OK   view {}   saved={}", used_view, saved)
                   : fmt::format("SEARCH...          saved={}", saved),
                {12, 34}, cv::FONT_HERSHEY_SIMPLEX, 0.9,
                ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);

    cv::imshow("CAPTURE", vis);
    int k = cv::waitKey(1);
    if (k == 'q' || k == 27) break;
    if (k == 'r') { last_good = -1; std::cout << "view cache reset" << std::endl; }
    if (k == 's' && ok) {
      ++saved;
      auto p = fmt::format("{}/{}.jpg", out, saved);
      cv::imwrite(p, img);
      std::cout << "saved " << p << " via view " << used_view << std::endl;
    }
  }
  std::cout << "total " << saved << std::endl;
  return 0;
}
