#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>

// Inspect tiny_resnet.onnx raw output on a synthetic 32x32 white digit patch,
// mirroring Classifier::classify preprocessing exactly.
int main(int argc, char * argv[])
{
  const std::string model = argc > 1 ? argv[1] : "assets/tiny_resnet.onnx";

  cv::Mat gray(60, 60, CV_8UC1, cv::Scalar(220));
  cv::putText(gray, "3", {14, 46}, cv::FONT_HERSHEY_SIMPLEX, 1.6, cv::Scalar(20), 4);

  auto input = cv::Mat(32, 32, CV_8UC1, cv::Scalar(0));
  double scale = std::min(32.0 / gray.cols, 32.0 / gray.rows);
  int h = static_cast<int>(gray.rows * scale);
  int w = static_cast<int>(gray.cols * scale);
  cv::resize(gray, input(cv::Rect(0, 0, w, h)), {w, h});

  auto net = cv::dnn::readNetFromONNX(model);
  auto blob = cv::dnn::blobFromImage(input, 1.0 / 255.0, cv::Size(), cv::Scalar());
  net.setInput(blob);
  cv::Mat out = net.forward();

  std::cout << "output dims: ";
  for (int i = 0; i < out.dims; ++i) std::cout << out.size[i] << " ";
  std::cout << "\nraw values: ";
  cv::Mat flat = out.reshape(1, 1);
  for (int i = 0; i < flat.cols; ++i) std::cout << flat.at<float>(0, i) << " ";
  std::cout << std::endl;

  return 0;
}
