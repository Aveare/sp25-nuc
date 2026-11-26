#include <iostream>
#include <opencv2/opencv.hpp>

// Offline check: can the crop+upscale strategy find the grid in an existing image?
int main(int argc, char * argv[])
{
  const std::string path = argc > 1 ? argv[1] : "/tmp/bd35.png";
  const int cols = argc > 2 ? std::stoi(argv[2]) : 10;
  const int rows = argc > 3 ? std::stoi(argv[3]) : 7;

  cv::Mat frame = cv::imread(path);
  if (frame.empty()) { std::cout << "no image\n"; return 1; }
  cv::Size pattern(cols, rows);

  // 1) direct
  std::vector<cv::Point2f> centers;
  bool direct = cv::findCirclesGrid(frame, pattern, centers);
  std::cout << "direct: " << (direct ? "FOUND" : "no") << " pts=" << centers.size() << "\n";

  // 2) sweep crop rects around the high-contrast area, upscale, retry
  cv::Mat gray;
  cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

  struct Cand { int x, y, w, h; double scale; };
  std::vector<Cand> cands;
  for (int sc = 2; sc <= 4; ++sc)
    for (int yy = 100; yy <= 400; yy += 60)
      for (int xx = 100; xx <= 800; xx += 60)
        cands.push_back({xx, yy, 640, 400, (double)sc});

  int best = 0;
  for (auto & c : cands) {
    cv::Rect r(c.x, c.y, c.w, c.h);
    if ((r & cv::Rect(0, 0, frame.cols, frame.rows)) != r) continue;
    cv::Mat crop = frame(r), up;
    cv::resize(crop, up, {}, c.scale, c.scale, cv::INTER_CUBIC);
    centers.clear();
    if (cv::findCirclesGrid(up, pattern, centers)) {
      std::cout << "FOUND via crop(" << c.x << "," << c.y << "," << c.w << "," << c.h
                << ") scale=" << c.scale << " pts=" << centers.size() << "\n";
      best = (int)centers.size();
      break;
    }
    // even if the full grid fails, track how many points the blob detector matched
    if ((int)centers.size() > best) best = (int)centers.size();
  }

  if (!best) std::cout << "no grid found in any crop\n";
  return 0;
}
