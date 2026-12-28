#ifndef AUTOAIM_USBCDC_LIGHTBAR_PAIR_HPP
#define AUTOAIM_USBCDC_LIGHTBAR_PAIR_HPP

#include <algorithm>
#include <cmath>
#include <list>
#include <vector>

#include "tasks/auto_aim/armor.hpp"

struct PairRejectStats
{
  int angle = 0;
  int middle = 0;
  int ratio = 0;
  int side = 0;
  int rect = 0;
  int ydiff = 0;
  int dup = 0;
  int overlap = 0;
  int lenmis = 0;
  int span = 0;
};

inline auto_aim::Color get_lb_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour)
{
  int red_sum = 0, blue_sum = 0;
  for (const auto & p : contour) {
    const auto & pix = bgr_img.at<cv::Vec3b>(p);
    blue_sum += pix[0];
    red_sum += pix[2];
  }
  return blue_sum > red_sum ? auto_aim::Color::blue : auto_aim::Color::red;
}

inline bool try_make_armor(
  const auto_aim::Lightbar & left, const auto_aim::Lightbar & right, double max_ar, double max_sr,
  double max_ang_diff, double max_re, PairRejectStats & stats, auto_aim::Armor & armor,
  double & score)
{
  const double len_ratio =
    std::min(left.length, right.length) / std::max(1e-6, std::max(left.length, right.length));
  if (len_ratio < 0.62) {
    stats.lenmis++;
    return false;
  }

  double angle_diff = std::abs(left.angle - right.angle);
  if (angle_diff >= max_ang_diff) {
    stats.angle++;
    return false;
  }

  armor = auto_aim::Armor(left, right);
  if (armor.ratio <= 0.45 || armor.ratio >= max_ar) {
    stats.ratio++;
    return false;
  }
  if (armor.side_ratio >= max_sr) {
    stats.side++;
    return false;
  }
  if (armor.rectangular_error >= max_re) {
    stats.rect++;
    return false;
  }

  score = armor.rectangular_error * 4.0 + angle_diff * 4.0 + std::abs(armor.side_ratio - 1.0) * 2.0 +
          std::abs(armor.ratio - 2.3) * 0.4;
  return true;
}

inline double armor_iou(const auto_aim::Armor & a, const auto_aim::Armor & b)
{
  if (a.points.size() < 4 || b.points.size() < 4) return 0.0;
  const cv::Rect ra = cv::boundingRect(a.points);
  const cv::Rect rb = cv::boundingRect(b.points);
  const cv::Rect inter = ra & rb;
  const double inter_area = static_cast<double>(inter.area());
  const double union_area = static_cast<double>(ra.area() + rb.area()) - inter_area;
  if (union_area <= 1.0) return 0.0;
  return inter_area / union_area;
}

inline std::list<auto_aim::Armor> detect_lightbar_pairs(
  const cv::Mat & img, const cv::Mat & morph_kernel, auto_aim::Color enemy_color, double threshold,
  double min_lb_len, double max_ar, double max_sr, double max_ang_diff_deg, double max_re_deg,
  std::vector<auto_aim::Lightbar> & out_lightbars, PairRejectStats & stats)
{
  out_lightbars.clear();
  stats = {};

  std::vector<cv::Mat> bgr_ch(3);
  cv::split(img, bgr_ch);
  cv::Mat gray_img, binary_img;
  cv::max(cv::max(bgr_ch[0], bgr_ch[1]), bgr_ch[2], gray_img);
  cv::threshold(gray_img, binary_img, threshold, 255, cv::THRESH_BINARY);
  cv::morphologyEx(binary_img, binary_img, cv::MORPH_OPEN, morph_kernel);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

  const double max_angle_error = 45.0 * CV_PI / 180.0;
  const double max_angle_diff = max_ang_diff_deg * CV_PI / 180.0;
  const double max_re = max_re_deg * CV_PI / 180.0;

  std::size_t lb_id = 0;
  for (const auto & contour : contours) {
    auto lb = auto_aim::Lightbar(cv::minAreaRect(contour), lb_id);
    if (lb.angle_error >= max_angle_error) continue;
    if (lb.ratio <= 1.5 || lb.ratio >= 20.0) continue;
    if (lb.length <= min_lb_len) continue;
    lb.color = get_lb_color(img, contour);
    if (lb.color != enemy_color) continue;
    out_lightbars.emplace_back(lb);
    ++lb_id;
  }

  std::sort(out_lightbars.begin(), out_lightbars.end(), [](const auto & a, const auto & b) {
    return a.length > b.length;
  });
  std::vector<auto_aim::Lightbar> deduped;
  for (const auto & lb : out_lightbars) {
    bool duplicated = false;
    for (const auto & kept : deduped) {
      double dist = cv::norm(lb.center - kept.center);
      if (
        dist < 0.45 * std::max(lb.length, kept.length) &&
        std::abs(lb.center.x - kept.center.x) < 18.0) {
        duplicated = true;
        stats.dup++;
        break;
      }
    }
    if (!duplicated) deduped.push_back(lb);
  }
  std::vector<auto_aim::Lightbar> filtered;
  for (const auto & lb : deduped) {
    bool fragment = false;
    for (const auto & other : deduped) {
      if (other.length <= lb.length) continue;
      if (
        lb.length < 0.62 * other.length && std::abs(lb.center.x - other.center.x) < 28.0 &&
        std::abs(lb.center.y - other.center.y) < other.length) {
        fragment = true;
        stats.dup++;
        break;
      }
    }
    if (!fragment) filtered.push_back(lb);
  }
  out_lightbars.swap(filtered);
  for (std::size_t i = 0; i < out_lightbars.size(); ++i) out_lightbars[i].id = i;

  std::sort(out_lightbars.begin(), out_lightbars.end(), [](const auto & a, const auto & b) {
    return a.center.x < b.center.x;
  });

  struct Candidate
  {
    std::size_t l, r;
    double score;
    auto_aim::Armor armor;
  };
  std::vector<Candidate> cands;

  auto consider_pair = [&](std::size_t i, std::size_t j, bool check_middle) {
    const auto & left = out_lightbars[i];
    const auto & right = out_lightbars[j];
    double avg_len = 0.5 * (left.length + right.length);
    const double bar_dist = cv::norm(left.center - right.center);
    // A normal small plate is about 2 lightbar lengths wide. A pair that
    // reaches across two real plates is much wider, even when IoU is small.
    if (bar_dist > 3.35 * avg_len) {
      stats.span++;
      return;
    }
    if (std::abs(left.center.y - right.center.y) > 0.55 * avg_len) {
      stats.ydiff++;
      return;
    }
    if (check_middle) {
      for (std::size_t k = i + 1; k < j; ++k) {
        double y_min = std::min(left.center.y, right.center.y) - 0.6 * avg_len;
        double y_max = std::max(left.center.y, right.center.y) + 0.6 * avg_len;
        if (
          out_lightbars[k].center.y >= y_min && out_lightbars[k].center.y <= y_max &&
          out_lightbars[k].length >= 0.60 * avg_len) {
          stats.middle++;
          return;
        }
      }
    }
    auto_aim::Armor armor(left, right);
    double score = 0;
    if (!try_make_armor(left, right, max_ar, max_sr, max_angle_diff, max_re, stats, armor, score))
      return;
    score += (std::abs(left.center.y - right.center.y) / avg_len) * 3.0;
    cands.push_back({i, j, score, armor});
  };

  for (std::size_t i = 0; i + 1 < out_lightbars.size(); ++i) consider_pair(i, i + 1, false);
  for (std::size_t i = 0; i < out_lightbars.size(); ++i) {
    for (std::size_t j = i + 2; j < out_lightbars.size(); ++j) consider_pair(i, j, true);
  }

  std::sort(cands.begin(), cands.end(), [](const Candidate & a, const Candidate & b) {
    return a.score < b.score;
  });

  std::vector<bool> used(out_lightbars.size(), false);
  std::list<auto_aim::Armor> armors;
  for (auto & c : cands) {
    if (used[c.l] || used[c.r]) continue;
    bool overlapped = false;
    for (const auto & kept : armors) {
      if (armor_iou(c.armor, kept) > 0.18) {
        overlapped = true;
        stats.overlap++;
        break;
      }
    }
    if (overlapped) continue;
    bool crosses_kept = false;
    const float c_min = std::min(c.armor.left.center.x, c.armor.right.center.x);
    const float c_max = std::max(c.armor.left.center.x, c.armor.right.center.x);
    for (const auto & kept : armors) {
      const float k_min = std::min(kept.left.center.x, kept.right.center.x);
      const float k_max = std::max(kept.left.center.x, kept.right.center.x);
      if (c_min < k_min - 2.0f && c_max > k_max + 2.0f) {
        crosses_kept = true;
        stats.span++;
        break;
      }
    }
    if (crosses_kept) continue;
    used[c.l] = used[c.r] = true;
    auto & a = c.armor;
    a.type = auto_aim::ArmorType::small;
    a.name = auto_aim::ArmorName::three;
    a.priority = auto_aim::ArmorPriority::first;
    a.confidence = 1.0;
    a.center_norm = cv::Point2f(a.center.x / img.cols, a.center.y / img.rows);
    armors.emplace_back(std::move(a));
  }
  return armors;
}

#endif
