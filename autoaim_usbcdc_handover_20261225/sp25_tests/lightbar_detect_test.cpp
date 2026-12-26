#include <fmt/core.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <list>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "io/camera.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/yaml.hpp"

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明 }"
  "{@config-path   | configs/standard3.yaml | yaml配置文件路径}"
  "{log            |                        | 可选CSV日志文件路径}"
  "{duration       | 0                      | 日志记录时长(秒), 0=不限}";

static auto_aim::Color get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour)
{
  int red_sum = 0, blue_sum = 0;
  for (const auto & p : contour) {
    const auto & pix = bgr_img.at<cv::Vec3b>(p);
    blue_sum += pix[0];
    red_sum += pix[2];
  }
  return blue_sum > red_sum ? auto_aim::Color::blue : auto_aim::Color::red;
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  auto log_path = cli.get<std::string>("log");
  double log_duration = cli.get<double>("duration");

  auto yaml = tools::load(config_path);

  double threshold = yaml["lightbar_threshold"].as<double>(210);
  double max_angle_error = yaml["max_angle_error"].as<double>(45) * CV_PI / 180.0;
  double max_angle_diff = 15.0 * CV_PI / 180.0;
  double min_lightbar_ratio = yaml["min_lightbar_ratio"].as<double>(1.5);
  double max_lightbar_ratio = yaml["max_lightbar_ratio"].as<double>(20);
  double min_lightbar_length = yaml["min_lightbar_length"].as<double>(8);
  double min_armor_ratio = yaml["min_armor_ratio"].as<double>(1);
  double max_armor_ratio = yaml["max_armor_ratio"].as<double>(5);
  double max_side_ratio = yaml["max_side_ratio"].as<double>(1.5);
  double max_rectangular_error =
    std::min(yaml["max_rectangular_error"].as<double>(25), 18.0) * CV_PI / 180.0;

  std::ofstream csv;
  if (!log_path.empty()) {
    csv.open(log_path);
    csv << "elapsed_s,frame,lightbars,pairs,lb_detail,pair_detail\n";
    csv.flush();
  }

  tools::Exiter exiter;
  io::Camera camera(config_path);

  double fps = 0.0;
  auto start_time = std::chrono::steady_clock::now();
  auto last_loop = start_time;
  std::size_t frame_idx = 0;
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  cv::Mat morph_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

  while (!exiter.exit()) {
    camera.read(img, timestamp);
    if (img.empty()) break;

    std::vector<cv::Mat> bgr_ch(3);
    cv::split(img, bgr_ch);
    cv::Mat gray_img, binary_img;
    cv::max(cv::max(bgr_ch[0], bgr_ch[1]), bgr_ch[2], gray_img);
    cv::threshold(gray_img, binary_img, threshold, 255, cv::THRESH_BINARY);
    cv::morphologyEx(binary_img, binary_img, cv::MORPH_OPEN, morph_kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    std::size_t lightbar_id = 0;
    std::vector<auto_aim::Lightbar> lightbars;
    for (const auto & contour : contours) {
      auto rotated_rect = cv::minAreaRect(contour);
      auto lightbar = auto_aim::Lightbar(rotated_rect, lightbar_id);
      if (lightbar.angle_error >= max_angle_error) continue;
      if (lightbar.ratio <= min_lightbar_ratio || lightbar.ratio >= max_lightbar_ratio) continue;
      if (lightbar.length <= min_lightbar_length) continue;
      lightbar.color = get_color(img, contour);
      lightbars.emplace_back(lightbar);
      lightbar_id += 1;
    }

    std::sort(lightbars.begin(), lightbars.end(), [](const auto & a, const auto & b) {
      return a.center.x < b.center.x;
    });

    struct Candidate {
      std::size_t l, r;
      double score;
      double angle_diff;
      auto_aim::Armor armor;
    };
    std::vector<Candidate> cands;
    for (std::size_t i = 0; i < lightbars.size(); ++i) {
      for (std::size_t j = i + 1; j < lightbars.size(); ++j) {
        if (lightbars[i].color != lightbars[j].color) continue;

        double angle_diff = std::abs(lightbars[i].angle - lightbars[j].angle);
        if (angle_diff >= max_angle_diff) continue;

        bool has_middle = false;
        for (std::size_t k = i + 1; k < j; ++k) {
          if (lightbars[k].color != lightbars[i].color) continue;
          double y_min = std::min(lightbars[i].center.y, lightbars[j].center.y) - 60.0;
          double y_max = std::max(lightbars[i].center.y, lightbars[j].center.y) + 60.0;
          if (lightbars[k].center.y >= y_min && lightbars[k].center.y <= y_max) {
            has_middle = true;
            break;
          }
        }
        if (has_middle) continue;

        auto armor = auto_aim::Armor(lightbars[i], lightbars[j]);
        if (armor.ratio <= min_armor_ratio || armor.ratio >= max_armor_ratio) continue;
        if (armor.side_ratio >= max_side_ratio) continue;
        if (armor.rectangular_error >= max_rectangular_error) continue;

        double score = armor.rectangular_error * 4.0 + angle_diff * 4.0 +
                       std::abs(armor.side_ratio - 1.0) * 2.0 +
                       std::abs(armor.ratio - 2.3) * 0.4;
        cands.push_back({i, j, score, angle_diff, armor});
      }
    }
    std::sort(cands.begin(), cands.end(), [](const Candidate & a, const Candidate & b) {
      return a.score < b.score;
    });

    std::vector<bool> used(lightbars.size(), false);
    std::vector<Candidate> pairs;
    for (const auto & c : cands) {
      if (used[c.l] || used[c.r]) continue;
      used[c.l] = used[c.r] = true;
      pairs.push_back(c);
    }

    auto loop_now = std::chrono::steady_clock::now();
    double loop_dt = std::chrono::duration<double>(loop_now - last_loop).count();
    double elapsed_s = std::chrono::duration<double>(loop_now - start_time).count();
    last_loop = loop_now;
    if (loop_dt > 0.0) {
      double inst_fps = 1.0 / loop_dt;
      fps = (fps == 0.0) ? inst_fps : 0.9 * fps + 0.1 * inst_fps;
    }

    if (csv.is_open() && (log_duration <= 0 || elapsed_s <= log_duration)) {
      std::string lb_s;
      for (std::size_t i = 0; i < lightbars.size(); ++i) {
        const auto & lb = lightbars[i];
        if (i) lb_s += ';';
        lb_s += fmt::format(
          "{}:({:.0f},{:.0f})L{:.1f}R{:.2f}A{:.1f}",
          lb.color == auto_aim::Color::blue ? "B" : "R",
          lb.center.x, lb.center.y, lb.length, lb.ratio, lb.angle * 180.0 / CV_PI);
      }
      std::string pr_s;
      for (std::size_t i = 0; i < pairs.size(); ++i) {
        const auto & p = pairs[i];
        if (i) pr_s += ';';
        pr_s += fmt::format(
          "{}[{}->{}]:({:.0f},{:.0f})ar{:.2f}sr{:.2f}re{:.1f}ad{:.1f}",
          p.armor.color == auto_aim::Color::blue ? "B" : "R",
          p.l, p.r, p.armor.center.x, p.armor.center.y,
          p.armor.ratio, p.armor.side_ratio,
          p.armor.rectangular_error * 180.0 / CV_PI,
          p.angle_diff * 180.0 / CV_PI);
      }
      csv << fmt::format("{:.3f},{},{},{},{},{}\n", elapsed_s, frame_idx, lightbars.size(), pairs.size(), lb_s, pr_s);
      if (frame_idx % 30 == 0) csv.flush();
    } else if (csv.is_open() && log_duration > 0 && elapsed_s > log_duration) {
      csv.flush();
      csv.close();
    }

    cv::Mat show = img.clone();

    for (const auto & lb : lightbars) {
      cv::Scalar c = (lb.color == auto_aim::Color::blue) ? cv::Scalar(255, 200, 0) : cv::Scalar(0, 100, 255);
      cv::line(show, lb.top, lb.bottom, c, 3);
      cv::circle(show, lb.center, 4, cv::Scalar(0, 255, 255), -1);
      auto tag = fmt::format("{}", lb.color == auto_aim::Color::blue ? "B" : "R");
      tools::draw_text(show, tag, cv::Point(cvRound(lb.top.x) + 4, cvRound(lb.top.y) - 6), c, 0.6, 2);
    }

    for (const auto & p : pairs) {
      const auto & armor = p.armor;
      std::vector<cv::Point> pts;
      for (const auto & pt : armor.points) pts.emplace_back(cv::Point(cvRound(pt.x), cvRound(pt.y)));
      cv::polylines(show, pts, true, cv::Scalar(0, 255, 0), 2);
      auto tag = fmt::format("{} pair", auto_aim::COLORS[armor.color]);
      tools::draw_text(show, tag, cv::Point(cvRound(armor.points[0].x), cvRound(armor.points[0].y) - 10), cv::Scalar(0, 255, 0), 0.6, 2);
    }

    std::string rec_tag = csv.is_open() ? fmt::format(" | REC {:.0f}/{:.0f}s", elapsed_s, log_duration) : "";
    auto head = fmt::format("FPS: {:.1f} | Lightbars: {} | Pairs: {}{}", fps, lightbars.size(), pairs.size(), rec_tag);
    tools::draw_text(show, head, cv::Point(10, 30), cv::Scalar(0, 255, 255), 0.75, 2);

    cv::imshow("lightbar_view", show);
    if (cv::waitKey(1) == 'q') break;
    ++frame_idx;
  }
  return 0;
}
