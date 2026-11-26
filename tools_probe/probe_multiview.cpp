#include <iostream>
#include <opencv2/opencv.hpp>

// Offline validation of the multi-view search strategy used by capture_calib4.
// For each saved image, report which view finds the 10x7 grid.
int main(int argc, char * argv[])
{
  const int cols = 10, rows = 7;
  const cv::Size pattern(cols, rows);

  struct View { cv::Rect r; float up; };
  std::vector<View> views;
  views.push_back({cv::Rect(0, 0, 1280, 720), 1.0f});
  {
    const int W = 720, H = 460, stepX = 280, stepY = 130;
    for (int y = 0; y + H <= 720; y += stepY)
      for (int x = 0; x + W <= 1280; x += stepX)
        views.push_back({cv::Rect(x, y, W, H), 2.0f});
  }

  for (int a = 1; a < argc; ++a) {
    cv::Mat img = cv::imread(argv[a]);
    if (img.empty()) { std::cout << argv[a] << " : unreadable\n"; continue; }

    std::cout << argv[a] << " : ";
    bool any = false;
    for (int vi = 0; vi < (int)views.size(); ++vi) {
      const auto & v = views[vi];
      cv::Mat crop = img(v.r), use;
      if (v.up != 1.0f) cv::resize(crop, use, {}, v.up, v.up, cv::INTER_CUBIC);
      else use = crop;

      std::vector<cv::Point2f> c;
      bool ok = cv::findCirclesGrid(use, pattern, c);
      if (!ok) {
        cv::Mat gray, eq, eq3;
        cv::cvtColor(use, gray, cv::COLOR_BGR2GRAY);
        cv::equalizeHist(gray, eq);
        cv::cvtColor(eq, eq3, cv::COLOR_GRAY2BGR);
        c.clear();
        ok = cv::findCirclesGrid(eq3, pattern, c);
      }
      if (ok) { std::cout << "view" << vi << " "; any = true; }
    }
    if (!any) std::cout << "NONE";
    std::cout << "\n";
  }
  return 0;
}
