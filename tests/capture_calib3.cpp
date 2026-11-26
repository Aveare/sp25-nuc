#include "io/camera.hpp"

#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <opencv2/opencv.hpp>

// Calibration capture with a tolerant circle-grid detector.
//
// findCirclesGrid fails as a whole unit: if even one dot in the 10x7 lattice is
// off-screen, blurry, or clipped it returns false and the frame is unusable.
// On a hand-held board that is almost always the case at first.
//
// This tool instead:
//   1. blobs dark, filled, round-ish components (area/fill/aspect filtered)
//   2. clusters their nearest-neighbour spacing (median)
//   3. rebuilds the 10x7 lattice by ordering dots along two basis vectors
//   4. accepts the frame only when all cols*rows points fit the lattice
//
// keys: s save | q quit | d dump current detection to /tmp
int main(int argc, char * argv[])
{
  const std::string cfg = argc > 1 ? argv[1] : "configs/calib_cam.yaml";
  const std::string out = argc > 2 ? argv[2] : "assets/img_calib";
  const int cols = argc > 3 ? std::stoi(argv[3]) : 10;
  const int rows = argc > 4 ? std::stoi(argv[4]) : 7;

  std::filesystem::create_directories(out);

  io::Camera cam(cfg);

  cv::namedWindow("CAPTURE", cv::WINDOW_NORMAL);
  cv::resizeWindow("CAPTURE", 1280, 720);
  cv::moveWindow("CAPTURE", 40, 40);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  int saved = 0;

  // returns ordered grid points (row-major) or empty
  auto fit_grid = [&](const cv::Mat & frame, std::string & why) -> std::vector<cv::Point2f> {
    std::vector<cv::Point2f> result;

    cv::Mat gray;
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    cv::Mat th;
    cv::threshold(gray, th, 0, 255, cv::THRESH_BINARY_INV + cv::THRESH_OTSU);

    cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3});
    cv::morphologyEx(th, th, cv::MORPH_OPEN, k);

    std::vector<std::vector<cv::Point>> cts;
    cv::findContours(th, cts, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<cv::Point2f> dots;
    std::vector<float> areas;
    for (auto & c : cts) {
      double a = cv::contourArea(c);
      if (a < 30 || a > 6000) continue;
      cv::Rect r = cv::boundingRect(c);
      double ar = (double)r.width / std::max(1, r.height);
      if (ar < 0.55 || ar > 1.8) continue;
      double fill = a / (double)(r.width * r.height);
      if (fill < 0.55) continue;  // must be a filled disc, not a ring/box
      auto m = cv::moments(c);
      dots.emplace_back((float)(m.m10 / m.m00), (float)(m.m01 / m.m00));
      areas.push_back((float)a);
    }

    why = fmt::format("dots={}", dots.size());
    if ((int)dots.size() < cols * rows) return result;

    // median nearest-neighbour spacing
    std::vector<float> nn;
    for (size_t i = 0; i < dots.size(); ++i) {
      float best_d = 1e9f;
      for (size_t j = 0; j < dots.size(); ++j) {
        if (i == j) continue;
        best_d = std::min(best_d, (float)cv::norm(dots[i] - dots[j]));
      }
      nn.push_back(best_d);
    }
    std::nth_element(nn.begin(), nn.begin() + nn.size() / 2, nn.end());
    const float spacing = nn[nn.size() / 2];
    if (spacing < 8.0f) return result;

    // pick the dot closest to the centroid as lattice origin, then build axes
    cv::Point2f c0(0, 0);
    for (auto & p : dots) c0 += p;
    c0 *= 1.0f / dots.size();

    // two dominant directions: use PCA on the dot cloud
    cv::Mat data((int)dots.size(), 2, CV_32F);
    for (size_t i = 0; i < dots.size(); ++i) {
      data.at<float>((int)i, 0) = dots[i].x;
      data.at<float>((int)i, 1) = dots[i].y;
    }
    cv::PCA pca(data, cv::Mat(), cv::PCA::DATA_AS_ROW);
    cv::Point2f e1(pca.eigenvectors.at<float>(0, 0), pca.eigenvectors.at<float>(0, 1));
    cv::Point2f e2(-e1.y, e1.x);
    e1 *= spacing;
    e2 *= spacing;

    // try both axes as the "column" direction and both signs; keep the orientation
    // that matches the most dots to lattice nodes
    std::vector<cv::Point2f> best;
    for (int flip_a = 0; flip_a < 2; ++flip_a) {
      for (int flip_b = 0; flip_b < 2; ++flip_b) {
        cv::Point2f u = flip_a ? -e1 : e1;
        cv::Point2f v = flip_b ? -e2 : e2;
        for (int swap = 0; swap < 2; ++swap) {
          cv::Point2f U = swap ? v : u;
          cv::Point2f V = swap ? u : v;
          std::vector<cv::Point2f> lattice;
          lattice.reserve(cols * rows);
          int matched = 0;
          for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
              cv::Point2f target = c0 + U * (float)(c - cols / 2) + V * (float)(r - rows / 2);
              float best_d = 1e9f;
              cv::Point2f best_p;
              for (auto & p : dots) {
                float d = (float)cv::norm(p - target);
                if (d < best_d) { best_d = d; best_p = p; }
              }
              if (best_d < spacing * 0.4f) {
                ++matched;
                lattice.push_back(best_p);
              } else {
                lattice.clear();
                break;
              }
            }
            if (lattice.empty()) break;
          }
          if ((int)lattice.size() == cols * rows && matched > (int)best.size()) best = lattice;
        }
      }
    }

    why = fmt::format("dots={} spacing={:.1f} matched={}", dots.size(), spacing, best.size());
    return best;
  };

  std::cout << "CAPTURE ready, grid " << cols << "x" << rows
            << "\n  s=save  q=quit\n" << std::flush;

  while (true) {
    cam.read(img, ts);
    if (img.empty()) continue;

    std::string why;
    auto grid = fit_grid(img, why);
    bool ok = (int)grid.size() == cols * rows;

    cv::Mat vis = img.clone();
    for (auto & p : grid) cv::circle(vis, p, 6, {0, 255, 0}, 2);
    if (ok)
      for (size_t i = 1; i < grid.size(); ++i)
        cv::line(vis, grid[i - 1], grid[i], {0, 180, 255}, 1);

    cv::putText(vis, (ok ? "GRID OK  " : "SEARCH  ") + why + fmt::format("  saved={}", saved),
                {12, 34}, cv::FONT_HERSHEY_SIMPLEX, 0.85,
                ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);

    cv::imshow("CAPTURE", vis);
    int k = cv::waitKey(1);
    if (k == 'q' || k == 27) break;
    if (k == 's' && ok) {
      ++saved;
      auto p = fmt::format("{}/{}.jpg", out, saved);
      cv::imwrite(p, img);
      std::cout << "saved " << p << " (" << why << ")" << std::endl;
    }
  }
  std::cout << "total " << saved << std::endl;
  return 0;
}
