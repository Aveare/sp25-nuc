#include <iostream>
#include <opencv2/opencv.hpp>

// Try every circle-grid detection variant on a saved image, so we can tell whether
// the board is undetectable (bad image) or just needs different detector flags.
int main(int argc, char * argv[])
{
  const std::string path = argc > 1 ? argv[1] : "/tmp/bd25.png";
  const int cols = argc > 2 ? std::stoi(argv[2]) : 10;
  const int rows = argc > 3 ? std::stoi(argv[3]) : 7;

  cv::Mat img = cv::imread(path, cv::IMREAD_GRAYSCALE);
  if (img.empty()) {
    std::cout << "cannot read " << path << std::endl;
    return 1;
  }
  std::cout << "image " << img.cols << "x" << img.rows << std::endl;

  cv::Size pat(cols, rows);

  struct Variant {
    const char * name;
    int flags;
  };
  const Variant variants[] = {
    {"SYMMETRIC_GRID", cv::CALIB_CB_SYMMETRIC_GRID},
    {"ASYMMETRIC_GRID", cv::CALIB_CB_ASYMMETRIC_GRID},
    {"SYM|CLUSTERING", cv::CALIB_CB_SYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING},
    {"ASYM|CLUSTERING", cv::CALIB_CB_ASYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING},
  };

  std::vector<cv::Point2f> centers;

  for (const auto & v : variants) {
    centers.clear();
    bool ok = cv::findCirclesGrid(img, pat, centers, v.flags);
    std::cout << "  " << v.name << " : " << (ok ? "FOUND " : "no") << centers.size() << std::endl;
  }

  // also try a few normalisation strategies before detection
  cv::Mat eq;
  cv::equalizeHist(img, eq);
  centers.clear();
  bool ok_eq = cv::findCirclesGrid(eq, pat, centers);
  std::cout << "  equalized SYMMETRIC : " << (ok_eq ? "FOUND " : "no") << centers.size() << std::endl;

  cv::Mat blur;
  cv::GaussianBlur(img, blur, {5, 5}, 0);
  centers.clear();
  bool ok_bl = cv::findCirclesGrid(blur, pat, centers);
  std::cout << "  blurred SYMMETRIC   : " << (ok_bl ? "FOUND " : "no") << centers.size() << std::endl;

  // report image statistics used by the blob detector
  double mn, mx;
  cv::minMaxLoc(img, &mn, &mx);
  cv::Scalar mean, stddev;
  cv::meanStdDev(img, mean, stddev);
  std::cout << "min=" << mn << " max=" << mx << " mean=" << mean[0] << " std=" << stddev[0]
            << std::endl;

  return 0;
}
