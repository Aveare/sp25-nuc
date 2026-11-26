#include <iostream>
#include <opencv2/opencv.hpp>

// Offline replica of capture_calib3's lattice fitter, run on a saved image.
int main(int argc, char * argv[])
{
  const std::string path = argc > 1 ? argv[1] : "/tmp/bd35.png";
  const int cols = argc > 2 ? std::stoi(argv[2]) : 10;
  const int rows = argc > 3 ? std::stoi(argv[3]) : 7;

  cv::Mat img = cv::imread(path);
  if (img.empty()) { std::cout << "no image " << path << "\n"; return 1; }

  cv::Mat gray;
  cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  cv::Mat th;
  cv::threshold(gray, th, 0, 255, cv::THRESH_BINARY_INV + cv::THRESH_OTSU);
  cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3});
  cv::morphologyEx(th, th, cv::MORPH_OPEN, k);

  std::vector<std::vector<cv::Point>> cts;
  cv::findContours(th, cts, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  std::vector<cv::Point2f> dots;
  for (auto & c : cts) {
    double a = cv::contourArea(c);
    if (a < 30 || a > 6000) continue;
    cv::Rect r = cv::boundingRect(c);
    double ar = (double)r.width / std::max(1, r.height);
    if (ar < 0.55 || ar > 1.8) continue;
    if (a / (double)(r.width * r.height) < 0.55) continue;
    auto m = cv::moments(c);
    dots.emplace_back((float)(m.m10 / m.m00), (float)(m.m01 / m.m00));
  }
  std::cout << "dots found: " << dots.size() << "  need " << cols * rows << "\n";

  if ((int)dots.size() < cols * rows) {
    std::cout << "RESULT: insufficient dots -> board too small or partially out of frame\n";
    return 0;
  }

  std::vector<float> nn;
  for (size_t i = 0; i < dots.size(); ++i) {
    float b = 1e9f;
    for (size_t j = 0; j < dots.size(); ++j)
      if (i != j) b = std::min(b, (float)cv::norm(dots[i] - dots[j]));
    nn.push_back(b);
  }
  std::nth_element(nn.begin(), nn.begin() + nn.size() / 2, nn.end());
  float spacing = nn[nn.size() / 2];
  std::cout << "median spacing: " << spacing << " px\n";

  cv::Point2f c0(0, 0);
  for (auto & p : dots) c0 += p;
  c0 *= 1.0f / dots.size();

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

  std::vector<cv::Point2f> best;
  for (int fa = 0; fa < 2; ++fa)
    for (int fb = 0; fb < 2; ++fb)
      for (int sw = 0; sw < 2; ++sw) {
        cv::Point2f u = fa ? -e1 : e1, v = fb ? -e2 : e2;
        cv::Point2f U = sw ? v : u, V = sw ? u : v;
        std::vector<cv::Point2f> lat;
        int matched = 0;
        for (int r = 0; r < rows; ++r) {
          for (int c = 0; c < cols; ++c) {
            cv::Point2f t = c0 + U * (float)(c - cols / 2) + V * (float)(r - rows / 2);
            float bd = 1e9f;
            cv::Point2f bp;
            for (auto & p : dots) {
              float d = (float)cv::norm(p - t);
              if (d < bd) { bd = d; bp = p; }
            }
            if (bd < spacing * 0.4f) { ++matched; lat.push_back(bp); }
            else { lat.clear(); break; }
          }
          if (lat.empty()) break;
        }
        if ((int)lat.size() == cols * rows && matched > (int)best.size()) best = lat;
      }

  std::cout << "RESULT: lattice " << best.size() << "/" << cols * rows << "\n";
  if ((int)best.size() == cols * rows) {
    std::cout << "  OK - this frame would be accepted\n";
    cv::Mat vis = img.clone();
    for (size_t i = 0; i < best.size(); ++i) {
      cv::circle(vis, best[i], 5, {0, 255, 0}, 2);
      if (i) cv::line(vis, best[i - 1], best[i], {0, 180, 255}, 1);
    }
    cv::imwrite("/tmp/lattice.png", vis);
  }
  return 0;
}
