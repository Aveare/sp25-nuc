#include "io/camera.hpp"
#include <opencv2/opencv.hpp>
#include <filesystem>
#include <fstream>
#include <chrono>
#include <iostream>

int main(int argc, char **argv) {
  const std::string out = argv[2];
  const std::string live = "/tmp/rm_calib_live";
  std::filesystem::create_directories(out);
  std::filesystem::create_directories(live);
  io::Camera cam(argv[1]);
  cv::Mat image;
  std::chrono::steady_clock::time_point ts;
  auto last = std::chrono::steady_clock::now();
  int saved = 0;
  for (const auto &entry : std::filesystem::directory_iterator(out)) {
    if (entry.path().extension() != ".jpg") continue;
    const auto name = entry.path().stem().string();
    if (!name.empty() && name.find_first_not_of("0123456789") == std::string::npos)
      saved = std::max(saved, std::stoi(name));
  }
  std::ofstream(live + "/count") << saved;
  while (true) {
    cam.read(image, ts);
    if (image.empty()) continue;
    if (std::filesystem::exists(live + "/save")) {
      const std::string path = out + "/" + std::to_string(saved + 1) + ".jpg";
      if (std::filesystem::exists(path)) {
        std::cerr << "Refusing to overwrite " << path << std::endl;
        return 2;
      }
      if (cv::imwrite(path, image, {cv::IMWRITE_JPEG_QUALITY, 100})) {
        ++saved;
        std::ofstream(live + "/count") << saved;
        std::filesystem::remove(live + "/save");
        std::cout << "saved " << path << std::endl;
      }
    }
    auto now = std::chrono::steady_clock::now();
    if (now - last < std::chrono::milliseconds(65)) continue;
    last = now;
    cv::Mat preview;
    cv::resize(image, preview, {}, 0.75, 0.75, cv::INTER_AREA);
    if (cv::imwrite(live + "/next.jpg", preview, {cv::IMWRITE_JPEG_QUALITY, 60}))
      std::filesystem::rename(live + "/next.jpg", live + "/frame.jpg");
  }
}
