#include <fmt/core.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <sstream>
#include <condition_variable>
#include <deque>
#include <list>
#include <mutex>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <fstream>
#include <unistd.h>
#endif

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/gimbal/sp_usbcdc_protocol.h"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/classifier.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

#if __has_include("lightbar_pair.hpp")
#include "lightbar_pair.hpp"
#include "control_strategy.hpp"
#else
#include "src/lightbar_pair.hpp"
#include "src/control_strategy.hpp"
#endif

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | configs/usbcdc.yaml | yaml配置文件路径 }";

using namespace std::chrono_literals;

constexpr const char * kBuildId = "usbcdc-main-r23";

struct PlanSnapshot
{
  uint64_t seq = 0;
  uint8_t tx_mode = 0;
  float cmd_yaw = 0;
  float cmd_pitch = 0;
  float cmd_pitch_vel = 0;
  float cmd_pitch_acc = 0;
  float ref_yaw = 0;
  float ref_pitch = 0;
  int plan_id = -1;
  double send_dt = 0.01;
  double yaw_err = 0;
  const char * ctrl_name = "IDLE";
  bool fire_window = false;
  std::vector<Eigen::Vector4d> pred_xyza;
};

#ifdef __linux__
static std::string runtime_exe_path()
{
  char buf[512] = {};
  const ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
  if (n <= 0) return {};
  return std::string(buf, static_cast<size_t>(n));
}

static bool runtime_matches_disk(std::string & detail)
{
  const std::string exe = runtime_exe_path();
  detail = exe;
  if (exe.empty()) return false;
  if (exe.find("(deleted)") != std::string::npos) return false;
  std::ifstream self("/proc/self/exe", std::ios::binary);
  std::ifstream disk(exe, std::ios::binary);
  if (!self || !disk) return false;
  self.seekg(0, std::ios::end);
  disk.seekg(0, std::ios::end);
  if (self.tellg() != disk.tellg()) return false;
  self.seekg(0);
  disk.seekg(0);
  constexpr std::size_t kChunk = 1 << 16;
  std::string a(kChunk, '\0'), b(kChunk, '\0');
  while (self && disk) {
    self.read(a.data(), static_cast<std::streamsize>(kChunk));
    disk.read(b.data(), static_cast<std::streamsize>(kChunk));
    const auto na = self.gcount();
    const auto nb = disk.gcount();
    if (na != nb || a.compare(0, static_cast<size_t>(na), b, 0, static_cast<size_t>(nb)) != 0)
      return false;
    if (na == 0) break;
  }
  return true;
}
#endif


struct TimingStats
{
  double capture_ms = 0;
  double pose_ms = 0;
  double detect_ms = 0;
  double track_ms = 0;
  double ctrl_ms = 0;
  double draw_ms = 0;
  double e2e_ms = 0;
  double delay_s = 0;
};

struct ViewSnapshot
{
  cv::Mat img;
  std::vector<auto_aim::Lightbar> lightbars;
  std::list<auto_aim::Armor> armors;
  std::list<auto_aim::Target> targets;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  io::GimbalState gs{};
  io::GimbalMode mode = io::GimbalMode::IDLE;
  uint8_t tx_mode = SP_CMD_IDLE;
  float cmd_yaw = 0;
  float cmd_pitch = 0;
  float ref_yaw = 0;
  float ref_pitch = 0;
  int obs_id = -1;
  int plan_id = -1;
  double fps = 0;
  double px_dx = 0;
  double px_dy = 0;
  TimingStats timing;
  PairRejectStats rejects;
  bool use_lightbar_only = true;
  uint64_t seq = 0;
  uint64_t plan_seq = 0;
  std::vector<Eigen::Vector4d> pred_xyza;
  std::string build_id;
  bool runtime_ok = true;
  double yaw_err = 0;
  const char * ctrl_name = "IDLE";
  bool fire_window = false;
};

struct UiLogEntry
{
  std::string ts;
  std::string tag;
  std::string text;
  cv::Scalar color;
};

class UiLogRing
{
public:
  static constexpr std::size_t kMaxEntries = 500;

  void push(const std::string & tag, const std::string & msg, const cv::Scalar & color)
  {
    auto now = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm_buf{};
#ifdef __linux__
    localtime_r(&tt, &tm_buf);
#else
    localtime_s(&tm_buf, &tt);
#endif
    char tbuf[32];
    std::snprintf(
      tbuf, sizeof(tbuf), "%02d:%02d:%02d.%03d", tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec,
      static_cast<int>(ms.count()));

    std::lock_guard<std::mutex> lock(mu_);
    entries_.push_back(UiLogEntry{tbuf, tag, fmt::format("[{}] [{}] {}", tbuf, tag, msg), color});
    if (entries_.size() > kMaxEntries) entries_.pop_front();
  }

  std::vector<UiLogEntry> snapshot() const
  {
    std::lock_guard<std::mutex> lock(mu_);
    return {entries_.begin(), entries_.end()};
  }

private:
  mutable std::mutex mu_;
  std::deque<UiLogEntry> entries_;
};

static UiLogRing g_ui_log;

static std::string to_lower_ascii(std::string s)
{
  for (auto & ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  return s;
}

static bool match_log_filter(const std::string & line, const std::string & filter)
{
  if (filter.empty()) return true;
  const std::string low_line = to_lower_ascii(line);
  const std::string low_f = to_lower_ascii(filter);

  // Split by '|' for OR groups; within each group, whitespace-separated tokens are ANDed.
  std::size_t start = 0;
  while (start <= low_f.size()) {
    std::size_t bar = low_f.find('|', start);
    std::string group =
      (bar == std::string::npos) ? low_f.substr(start) : low_f.substr(start, bar - start);
    std::istringstream iss(group);
    std::string tok;
    bool has_tok = false;
    bool all_ok = true;
    while (iss >> tok) {
      has_tok = true;
      if (low_line.find(tok) == std::string::npos) {
        all_ok = false;
        break;
      }
    }
    if (has_tok && all_ok) return true;
    if (bar == std::string::npos) break;
    start = bar + 1;
  }
  return false;
}

struct DashboardState
{
  static constexpr int kMainH = 460;
  static constexpr int kLogH = 192;
  static constexpr int kTotalH = kMainH + kLogH;
  static constexpr int kVidW = 640;
  static constexpr int kInfoW = 230;
  static constexpr int kPlotColW = 196;
  static constexpr int kPlotW = kPlotColW * 3;
  static constexpr int kTotalW = kVidW + kInfoW + kPlotW;
  static constexpr std::size_t kHistMax = 600;

  std::deque<double> det_hist;
  std::deque<double> fps_hist;
  std::deque<double> arm_hist;
  std::deque<double> pxerr_hist;
  std::deque<double> yawerr_hist;
  std::deque<double> ekfw_hist;
  std::deque<double> rx_yaw_hist;
  std::deque<double> tx_yaw_hist;
  std::deque<double> rx_pitch_hist;
  std::deque<double> tx_pitch_hist;
  std::deque<double> rx_roll_hist;

  int plot_group = 0;       // 0: GIMBAL(YAW/PITCH TX+RX & ROLL), 1: PERF, 2: AIM
  int plot_offset = 0;      // 0 = LIVE, >0 = samples back in history
  int plot_window = 90;     // visible samples (30..300)
  bool paused = false;

  bool dragging_plot = false;
  int drag_start_x = 0;
  int drag_start_offset = 0;

  std::string log_filter;
  bool editing_filter = false;
  int preset_idx = 0;
  int log_scroll = 0;       // 0 = bottom (latest), >0 = lines up

  struct ChipBtn
  {
    cv::Rect rect;
    std::string label;
    std::string filter;
  };
  std::vector<ChipBtn> chips;
  cv::Rect grp_btn_rect{kVidW + kInfoW + 6, 4, kPlotW - 12, 20};

  void clamp_plot()
  {
    plot_window = std::clamp(plot_window, 30, 300);
    int max_off = std::max(0, static_cast<int>(det_hist.size()) - plot_window);
    plot_offset = std::clamp(plot_offset, 0, max_off);
  }
};

static void on_dashboard_mouse(int event, int x, int y, int flags, void * userdata)
{
  auto * st = reinterpret_cast<DashboardState *>(userdata);
  if (!st) return;

  const int plot_x0 = DashboardState::kVidW + DashboardState::kInfoW;
  const bool in_plot = (x >= plot_x0 && x < DashboardState::kTotalW && y >= 0 && y < DashboardState::kMainH);
  const bool in_log = (y >= DashboardState::kMainH && y < DashboardState::kTotalH);

  if (event == cv::EVENT_LBUTTONDOWN) {
    if (st->grp_btn_rect.contains(cv::Point(x, y))) {
      if (st->plot_offset > 0 || st->paused) {
        st->plot_offset = 0;
        st->paused = false;
      } else {
        st->paused = true;
      }
      return;
    }
    if (in_log) {
      for (const auto & chip : st->chips) {
        if (chip.rect.contains(cv::Point(x, y))) {
          st->log_filter = chip.filter;
          st->editing_filter = false;
          st->log_scroll = 0;
          return;
        }
      }
    }
    if (in_plot) {
      st->dragging_plot = true;
      st->drag_start_x = x;
      st->drag_start_offset = st->plot_offset;
    }
  } else if (event == cv::EVENT_MOUSEMOVE) {
    if (st->dragging_plot) {
      const int dx = x - st->drag_start_x;
      const double samples_per_px =
        static_cast<double>(st->plot_window) / std::max(1, DashboardState::kPlotColW - 20);
      st->plot_offset = st->drag_start_offset + static_cast<int>(std::round(dx * samples_per_px));
      st->clamp_plot();
    }
  } else if (event == cv::EVENT_LBUTTONUP) {
    st->dragging_plot = false;
  } else if (event == cv::EVENT_MOUSEWHEEL) {
    const int delta = cv::getMouseWheelDelta(flags);
    if (in_plot) {
      st->plot_window += (delta > 0 ? -15 : 15);
      st->clamp_plot();
    } else if (in_log) {
      st->log_scroll = std::max(0, st->log_scroll + (delta > 0 ? 2 : -2));
    }
  }
}

static void draw_sparkline(
  cv::Mat & panel, const cv::Rect & box, const std::deque<double> & hist, int offset, int win_len,
  double min_span, bool force_zero_base, const cv::Scalar & color, const std::string & title,
  const std::string & unit)
{
  cv::rectangle(panel, box, cv::Scalar(22, 24, 28), cv::FILLED);
  cv::rectangle(panel, box, cv::Scalar(55, 60, 70), 1);

  const int total = static_cast<int>(hist.size());
  const int end_idx = std::max(0, total - offset);
  const int start_idx = std::max(0, end_idx - win_len);
  const int count = end_idx - start_idx;

  const double cur_val = (end_idx > 0 && end_idx <= total) ? hist[end_idx - 1] : 0.0;
  std::string val_str = fmt::format("{:.1f}{}", cur_val, unit);

  cv::putText(
    panel, title, cv::Point(box.x + 6, box.y + 14), cv::FONT_HERSHEY_SIMPLEX, 0.36,
    cv::Scalar(165, 175, 190), 1, cv::LINE_AA);
  int bl = 0;
  cv::Size vsz = cv::getTextSize(val_str, cv::FONT_HERSHEY_SIMPLEX, 0.38, 1, &bl);
  cv::putText(
    panel, val_str, cv::Point(box.x + box.width - vsz.width - 5, box.y + 14),
    cv::FONT_HERSHEY_SIMPLEX, 0.38, color, 1, cv::LINE_AA);

  const int gx = box.x + 6;
  const int gy = box.y + 22;
  const int gw = box.width - 12;
  const int gh = box.height - 34;
  if (gw <= 4 || gh <= 4 || count < 2) return;

  double vmin = hist[start_idx];
  double vmax = hist[start_idx];
  double vsum = 0.0;
  for (int i = start_idx; i < end_idx; ++i) {
    vmin = std::min(vmin, hist[i]);
    vmax = std::max(vmax, hist[i]);
    vsum += hist[i];
  }
  const double vmean = vsum / count;

  double ylo = force_zero_base ? std::min(0.0, vmin) : vmin;
  double yhi = vmax;
  double span = yhi - ylo;
  if (span < min_span) {
    const double mid = 0.5 * (ylo + yhi);
    ylo = force_zero_base ? std::min(0.0, vmin) : (mid - 0.5 * min_span);
    yhi = ylo + min_span;
  } else {
    const double pad = span * 0.15;
    ylo = force_zero_base ? std::min(0.0, ylo) : (ylo - pad);
    yhi += pad;
  }
  const double yrange = std::max(yhi - ylo, 1e-6);

  // Horizontal grid lines
  for (int k = 1; k <= 2; ++k) {
    int yy = gy + gh * k / 3;
    cv::line(panel, cv::Point(gx, yy), cv::Point(gx + gw, yy), cv::Scalar(38, 42, 50), 1);
  }
  // Mean dashed reference line
  {
    double mv = std::clamp((vmean - ylo) / yrange, 0.0, 1.0);
    int my = gy + gh - static_cast<int>(mv * gh);
    for (int xx = gx; xx < gx + gw; xx += 6) {
      cv::line(panel, cv::Point(xx, my), cv::Point(std::min(xx + 3, gx + gw), my), cv::Scalar(70, 78, 92), 1);
    }
  }

  // Curve + dots
  const bool draw_dots = (count <= 95);
  for (int i = 1; i < count; ++i) {
    double v0 = std::clamp((hist[start_idx + i - 1] - ylo) / yrange, 0.0, 1.0);
    double v1 = std::clamp((hist[start_idx + i] - ylo) / yrange, 0.0, 1.0);
    int x0 = gx + static_cast<int>((i - 1) * gw / std::max(1, count - 1));
    int x1 = gx + static_cast<int>(i * gw / std::max(1, count - 1));
    int y0 = gy + gh - static_cast<int>(v0 * gh);
    int y1 = gy + gh - static_cast<int>(v1 * gh);
    cv::line(panel, cv::Point(x0, y0), cv::Point(x1, y1), color, 1, cv::LINE_AA);
    if (draw_dots && (i % 2 == 0 || i == count - 1)) {
      cv::circle(panel, cv::Point(x1, y1), 2, color, cv::FILLED);
    }
  }

  // Min / Max / Mean footer
  cv::putText(
    panel, fmt::format("max:{:.1f} min:{:.1f} avg:{:.1f}", vmax, vmin, vmean),
    cv::Point(box.x + 5, box.y + box.height - 3), cv::FONT_HERSHEY_SIMPLEX, 0.30,
    cv::Scalar(125, 135, 150), 1, cv::LINE_AA);
}

static void draw_dual_sparkline(
  cv::Mat & panel, const cv::Rect & box, const std::deque<double> & hist_a,
  const std::deque<double> & hist_b, int offset, int win_len, double min_span,
  const cv::Scalar & color_a, const cv::Scalar & color_b, const std::string & title,
  const std::string & tag_a, const std::string & tag_b, const std::string & unit)
{
  cv::rectangle(panel, box, cv::Scalar(22, 24, 28), cv::FILLED);
  cv::rectangle(panel, box, cv::Scalar(55, 60, 70), 1);

  const int total = static_cast<int>(std::min(hist_a.size(), hist_b.size()));
  const int end_idx = std::max(0, total - offset);
  const int start_idx = std::max(0, end_idx - win_len);
  const int count = end_idx - start_idx;

  const double cur_a = (end_idx > 0 && end_idx <= total) ? hist_a[end_idx - 1] : 0.0;
  const double cur_b = (end_idx > 0 && end_idx <= total) ? hist_b[end_idx - 1] : 0.0;

  cv::putText(
    panel, title, cv::Point(box.x + 5, box.y + 13), cv::FONT_HERSHEY_SIMPLEX, 0.34,
    cv::Scalar(165, 175, 190), 1, cv::LINE_AA);
  std::string va = fmt::format("{}:{:+.1f}", tag_a, cur_a);
  std::string vb = fmt::format("{}:{:+.1f}{}", tag_b, cur_b, unit);
  cv::putText(
    panel, va, cv::Point(box.x + 52, box.y + 13), cv::FONT_HERSHEY_SIMPLEX, 0.32, color_a, 1,
    cv::LINE_AA);
  cv::putText(
    panel, vb, cv::Point(box.x + 114, box.y + 13), cv::FONT_HERSHEY_SIMPLEX, 0.32, color_b, 1,
    cv::LINE_AA);

  const int gx = box.x + 6;
  const int gy = box.y + 21;
  const int gw = box.width - 12;
  const int gh = box.height - 33;
  if (gw <= 4 || gh <= 4 || count < 2) return;

  double vmin = std::min(hist_a[start_idx], hist_b[start_idx]);
  double vmax = std::max(hist_a[start_idx], hist_b[start_idx]);
  for (int i = start_idx; i < end_idx; ++i) {
    vmin = std::min({vmin, hist_a[i], hist_b[i]});
    vmax = std::max({vmax, hist_a[i], hist_b[i]});
  }

  double ylo = vmin;
  double yhi = vmax;
  double span = yhi - ylo;
  if (span < min_span) {
    const double mid = 0.5 * (ylo + yhi);
    ylo = mid - 0.5 * min_span;
    yhi = mid + 0.5 * min_span;
  } else {
    const double pad = span * 0.15;
    ylo -= pad;
    yhi += pad;
  }
  const double yrange = std::max(yhi - ylo, 1e-6);

  for (int k = 1; k <= 2; ++k) {
    int yy = gy + gh * k / 3;
    cv::line(panel, cv::Point(gx, yy), cv::Point(gx + gw, yy), cv::Scalar(38, 42, 50), 1);
  }
  // Zero line if 0 is within range
  if (ylo < 0.0 && yhi > 0.0) {
    double zv = (0.0 - ylo) / yrange;
    int zy = gy + gh - static_cast<int>(zv * gh);
    for (int xx = gx; xx < gx + gw; xx += 6) {
      cv::line(panel, cv::Point(xx, zy), cv::Point(std::min(xx + 3, gx + gw), zy), cv::Scalar(68, 74, 86), 1);
    }
  }

  auto plot_series = [&](const std::deque<double> & h, const cv::Scalar & c, int thick, bool dots) {
    for (int i = 1; i < count; ++i) {
      double v0 = std::clamp((h[start_idx + i - 1] - ylo) / yrange, 0.0, 1.0);
      double v1 = std::clamp((h[start_idx + i] - ylo) / yrange, 0.0, 1.0);
      int x0 = gx + static_cast<int>((i - 1) * gw / std::max(1, count - 1));
      int x1 = gx + static_cast<int>(i * gw / std::max(1, count - 1));
      int y0 = gy + gh - static_cast<int>(v0 * gh);
      int y1 = gy + gh - static_cast<int>(v1 * gh);
      cv::line(panel, cv::Point(x0, y0), cv::Point(x1, y1), c, thick, cv::LINE_AA);
      if (dots && count <= 95 && (i % 3 == 0 || i == count - 1)) {
        cv::circle(panel, cv::Point(x1, y1), 2, c, cv::FILLED);
      }
    }
  };

  // Draw TX command first, then RX actual gimbal pose on top
  plot_series(hist_b, color_b, 1, false);
  plot_series(hist_a, color_a, 2, true);

  cv::putText(
    panel, fmt::format("hi:{:+.1f} lo:{:+.1f} d:{:+.1f}", vmax, vmin, cur_b - cur_a),
    cv::Point(box.x + 5, box.y + box.height - 3), cv::FONT_HERSHEY_SIMPLEX, 0.30,
    cv::Scalar(125, 135, 150), 1, cv::LINE_AA);
}

static void draw_debug_view(
  const ViewSnapshot & snap, auto_aim::Solver & solver, const std::string & mode_str,
  DashboardState & st)
{
  if (!st.paused) {
    const double px_err = snap.armors.empty() ? 0.0 : std::hypot(snap.px_dx, snap.px_dy);
    const double yaw_err_deg = snap.yaw_err * 57.2957795;
    double ekf_w = 0.0;
    if (!snap.targets.empty()) {
      ekf_w = snap.targets.front().ekf_x()[7];
    }
    constexpr double kRad2Deg = 57.2957795;
    const double rx_yaw_deg = snap.gs.yaw * kRad2Deg;
    const double rx_pitch_deg = snap.gs.pitch * kRad2Deg;
    const double tx_yaw_deg = (snap.tx_mode != SP_CMD_IDLE) ? (snap.cmd_yaw * kRad2Deg) : rx_yaw_deg;
    const double tx_pitch_deg = (snap.tx_mode != SP_CMD_IDLE) ? (snap.cmd_pitch * kRad2Deg) : rx_pitch_deg;
    const Eigen::Quaterniond qn = snap.q.normalized();
    const double sinr_cosp = 2.0 * (qn.w() * qn.x() + qn.y() * qn.z());
    const double cosr_cosp = 1.0 - 2.0 * (qn.x() * qn.x() + qn.y() * qn.y());
    const double rx_roll_deg = std::atan2(sinr_cosp, cosr_cosp) * kRad2Deg;

    st.det_hist.push_back(snap.timing.detect_ms);
    st.fps_hist.push_back(snap.fps);
    st.arm_hist.push_back(static_cast<double>(snap.armors.size()));
    st.pxerr_hist.push_back(px_err);
    st.yawerr_hist.push_back(yaw_err_deg);
    st.ekfw_hist.push_back(ekf_w);
    st.rx_yaw_hist.push_back(rx_yaw_deg);
    st.tx_yaw_hist.push_back(tx_yaw_deg);
    st.rx_pitch_hist.push_back(rx_pitch_deg);
    st.tx_pitch_hist.push_back(tx_pitch_deg);
    st.rx_roll_hist.push_back(rx_roll_deg);
    if (st.det_hist.size() > DashboardState::kHistMax) {
      st.det_hist.pop_front();
      st.fps_hist.pop_front();
      st.arm_hist.pop_front();
      st.pxerr_hist.pop_front();
      st.yawerr_hist.pop_front();
      st.ekfw_hist.pop_front();
      st.rx_yaw_hist.pop_front();
      st.tx_yaw_hist.pop_front();
      st.rx_pitch_hist.pop_front();
      st.tx_pitch_hist.pop_front();
      st.rx_roll_hist.pop_front();
    }
    st.clamp_plot();
  }

  cv::Mat show = snap.img.clone();
  for (const auto & lb : snap.lightbars) {
    cv::Scalar c =
      (lb.color == auto_aim::Color::blue) ? cv::Scalar(255, 200, 0) : cv::Scalar(0, 100, 255);
    cv::line(show, lb.top, lb.bottom, c, 3);
    cv::circle(show, lb.center, 4, cv::Scalar(0, 255, 255), -1);
  }
  for (const auto & armor : snap.armors) {
    std::vector<cv::Point> pts;
    for (const auto & p : armor.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
    cv::polylines(show, pts, true, cv::Scalar(0, 220, 255), 2);
    if (pts.size() == 4) {
      cv::line(show, pts[0], pts[2], cv::Scalar(0, 255, 80), 2);
      cv::line(show, pts[1], pts[3], cv::Scalar(0, 255, 80), 2);
    }
    auto label = fmt::format(
      "{} {} {:.0f}%", auto_aim::COLORS[armor.color], auto_aim::ARMOR_NAMES[armor.name],
      armor.confidence * 100.0);
    tools::draw_text(
      show, label, cv::Point(cvRound(armor.points[0].x), std::max(24, cvRound(armor.points[0].y) - 10)),
      cv::Scalar(0, 255, 120), 0.65, 2);
  }

  solver.set_R_gimbal2world(snap.q);
  if (!snap.targets.empty()) {
    const auto & tgt = snap.targets.front();
    auto ekf_x = tgt.ekf_x();
    std::vector<cv::Point3f> center_w{
      {static_cast<float>(ekf_x[0]), static_cast<float>(ekf_x[2]), static_cast<float>(ekf_x[4])}};
    auto center_px = solver.world2pixel(center_w);
    if (
      !center_px.empty() && center_px[0].x >= 0 && center_px[0].x < show.cols &&
      center_px[0].y >= 0 && center_px[0].y < show.rows) {
      cv::drawMarker(show, center_px[0], cv::Scalar(255, 0, 255), cv::MARKER_CROSS, 20, 2);
      tools::draw_text(
        show, "C", cv::Point(cvRound(center_px[0].x) + 8, cvRound(center_px[0].y) - 8),
        cv::Scalar(255, 0, 255), 0.6, 2);
    }

    auto xyza_list = tgt.armor_xyza_list();
    for (std::size_t idx = 0; idx < xyza_list.size(); ++idx) {
      const auto & xyza = xyza_list[idx];
      auto pts_f = solver.reproject_armor(xyza.head<3>(), xyza[3], tgt.armor_type, tgt.name);
      if (pts_f.size() != 4) continue;
      std::vector<cv::Point> pts;
      bool in_view = false;
      for (const auto & p : pts_f) {
        pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
        if (p.x >= -200 && p.x < show.cols + 200 && p.y >= -200 && p.y < show.rows + 200)
          in_view = true;
      }
      if (!in_view) continue;
      cv::Scalar box_color = (static_cast<int>(idx) == snap.plan_id) ? cv::Scalar(0, 255, 255)
                                                                    : cv::Scalar(255, 200, 0);
      const int box_thick = (static_cast<int>(idx) == snap.plan_id) ? 3 : 2;
      cv::polylines(show, pts, true, box_color, box_thick);
      tools::draw_text(
        show, fmt::format("#{}", idx), cv::Point(pts[0].x, std::max(20, pts[0].y - 6)), box_color,
        0.6, 2);
    }
  }

  double proj_dist = 2.0;
  if (!snap.targets.empty()) {
    auto ekf_x = snap.targets.front().ekf_x();
    double d = std::sqrt(ekf_x[0] * ekf_x[0] + ekf_x[2] * ekf_x[2] + ekf_x[4] * ekf_x[4]);
    if (d > 0.3 && d < 12.0) proj_dist = d;
  }
  auto yaw_pitch_to_world = [&](double y, double p, double dist) {
    return cv::Point3f(
      static_cast<float>(dist * std::cos(p) * std::cos(y)),
      static_cast<float>(dist * std::cos(p) * std::sin(y)),
      static_cast<float>(-dist * std::sin(p)));
  };
  {
    std::vector<cv::Point3f> bore_w{yaw_pitch_to_world(snap.gs.yaw, snap.gs.pitch, proj_dist)};
    auto bore_px = solver.world2pixel(bore_w);
    if (
      !bore_px.empty() && bore_px[0].x >= 0 && bore_px[0].x < show.cols && bore_px[0].y >= 0 &&
      bore_px[0].y < show.rows) {
      cv::drawMarker(show, bore_px[0], cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 36, 2);
      cv::circle(show, bore_px[0], 6, cv::Scalar(255, 255, 255), 1);
      tools::draw_text(
        show, "GUN", cv::Point(cvRound(bore_px[0].x) + 12, cvRound(bore_px[0].y) + 18),
        cv::Scalar(255, 255, 255), 0.55, 2);
    }

    if (snap.tx_mode != SP_CMD_IDLE) {
      std::vector<cv::Point3f> ref_w{yaw_pitch_to_world(snap.ref_yaw, snap.ref_pitch, proj_dist)};
      auto ref_px = solver.world2pixel(ref_w);
      if (
        !ref_px.empty() && ref_px[0].x >= 0 && ref_px[0].x < show.cols && ref_px[0].y >= 0 &&
        ref_px[0].y < show.rows) {
        cv::drawMarker(show, ref_px[0], cv::Scalar(0, 255, 255), cv::MARKER_TILTED_CROSS, 16, 2);
        tools::draw_text(
          show, "REF", cv::Point(cvRound(ref_px[0].x) + 10, cvRound(ref_px[0].y) + 16),
          cv::Scalar(0, 255, 255), 0.5, 2);
      }

      std::vector<cv::Point3f> aim_w{yaw_pitch_to_world(snap.cmd_yaw, snap.cmd_pitch, proj_dist)};
      auto aim_px = solver.world2pixel(aim_w);
      if (
        !aim_px.empty() && aim_px[0].x >= 0 && aim_px[0].x < show.cols && aim_px[0].y >= 0 &&
        aim_px[0].y < show.rows) {
        cv::circle(show, aim_px[0], 10, cv::Scalar(0, 0, 255), 2);
        cv::circle(show, aim_px[0], 3, cv::Scalar(0, 0, 255), -1);
        tools::draw_text(
          show, "AIM", cv::Point(cvRound(aim_px[0].x) + 12, cvRound(aim_px[0].y) - 8),
          cv::Scalar(0, 0, 255), 0.6, 2);
      }
    }
  }

  cv::Mat canvas(DashboardState::kTotalH, DashboardState::kTotalW, CV_8UC3, cv::Scalar(16, 18, 22));

  // 1. Left video
  cv::Mat vid_resized;
  cv::resize(show, vid_resized, cv::Size(DashboardState::kVidW, DashboardState::kMainH));
  vid_resized.copyTo(canvas(cv::Rect(0, 0, DashboardState::kVidW, DashboardState::kMainH)));

  // 2. Middle info panel
  cv::Mat info = canvas(cv::Rect(DashboardState::kVidW, 0, DashboardState::kInfoW, DashboardState::kMainH));
  cv::line(
    canvas, cv::Point(DashboardState::kVidW, 0), cv::Point(DashboardState::kVidW, DashboardState::kMainH),
    cv::Scalar(50, 55, 65), 1);

  auto put_kv = [&](int y, const std::string & k, const std::string & v, const cv::Scalar & vc) {
    cv::putText(info, k, cv::Point(8, y), cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(140, 150, 165), 1, cv::LINE_AA);
    cv::putText(info, v, cv::Point(86, y), cv::FONT_HERSHEY_SIMPLEX, 0.41, vc, 1, cv::LINE_AA);
  };

  cv::putText(info, "SP25 / USB-CDC", cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.54, cv::Scalar(235, 240, 245), 2, cv::LINE_AA);
  cv::putText(
    info, fmt::format("LIVE #{}  {}", snap.seq, snap.use_lightbar_only ? "LB+CLS" : "YOLO"),
    cv::Point(8, 40), cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(80, 230, 140), 1, cv::LINE_AA);
  cv::line(info, cv::Point(8, 48), cv::Point(DashboardState::kInfoW - 8, 48), cv::Scalar(50, 55, 65), 1);

  put_kv(68,  "CAPTURE", fmt::format("{:.1f} FPS", snap.fps), cv::Scalar(220, 230, 240));
  put_kv(87,  "DETECT",  fmt::format("{:.1f} ms", snap.timing.detect_ms), cv::Scalar(120, 210, 255));
  put_kv(106, "E2E/DLY", fmt::format("{:.1f}/{:.0f} ms", snap.timing.e2e_ms, snap.timing.delay_s * 1e3), cv::Scalar(200, 215, 230));
  put_kv(125, "MODE",    fmt::format("{} {}", mode_str, snap.ctrl_name), cv::Scalar(110, 235, 190));

  cv::line(info, cv::Point(8, 138), cv::Point(DashboardState::kInfoW - 8, 138), cv::Scalar(50, 55, 65), 1);
  cv::putText(
    info, fmt::format("PnP / {} armor", snap.armors.size()), cv::Point(8, 158),
    cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(235, 240, 245), 1, cv::LINE_AA);
  cv::putText(info, "SOLVER / GIMBAL FRAME", cv::Point(8, 174), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(195, 185, 95), 1, cv::LINE_AA);

  if (!snap.armors.empty()) {
    auto a = snap.armors.front();
    if (a.xyz_in_gimbal.norm() < 1e-4) solver.solve(a);
    const double rng = a.xyz_in_gimbal.norm();
    const double px_err = std::hypot(snap.px_dx, snap.px_dy);
    put_kv(196, "CLASS",  fmt::format("{} {}", auto_aim::COLORS[a.color], auto_aim::ARMOR_NAMES[a.name]), cv::Scalar(90, 235, 130));
    put_kv(215, "SCORE",  fmt::format("{:.1f} %", a.confidence * 100.0), cv::Scalar(90, 235, 130));
    put_kv(236, "X FWD",  fmt::format("{:+.3f} m", a.xyz_in_gimbal[0]), cv::Scalar(230, 235, 240));
    put_kv(255, "Y LEFT", fmt::format("{:+.3f} m", a.xyz_in_gimbal[1]), cv::Scalar(230, 235, 240));
    put_kv(274, "Z UP",   fmt::format("{:+.3f} m", a.xyz_in_gimbal[2]), cv::Scalar(230, 235, 240));
    put_kv(295, "RANGE",  fmt::format("~ {:.3f} m", rng), cv::Scalar(120, 220, 255));
    put_kv(314, "PX ERR", fmt::format("{:.2f} px", px_err), cv::Scalar(230, 235, 240));
  } else {
    put_kv(196, "CLASS",  "none", cv::Scalar(120, 125, 135));
    put_kv(215, "SCORE",  "--", cv::Scalar(120, 125, 135));
    put_kv(236, "X FWD",  "--", cv::Scalar(120, 125, 135));
    put_kv(255, "Y LEFT", "--", cv::Scalar(120, 125, 135));
    put_kv(274, "Z UP",   "--", cv::Scalar(120, 125, 135));
    put_kv(295, "RANGE",  "--", cv::Scalar(120, 125, 135));
    put_kv(314, "PX ERR", "--", cv::Scalar(120, 125, 135));
  }

  cv::line(info, cv::Point(8, 328), cv::Point(DashboardState::kInfoW - 8, 328), cv::Scalar(50, 55, 65), 1);
  cv::putText(info, "EKF / MCU USB-CDC", cv::Point(8, 348), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(90, 225, 190), 1, cv::LINE_AA);
  if (!snap.targets.empty()) {
    auto ex = snap.targets.front().ekf_x();
    put_kv(368, "EKF R/W", fmt::format("{:.3f}m {:+.2f}", ex[8], ex[7]), cv::Scalar(255, 240, 120));
  } else {
    put_kv(368, "EKF R/W", "--", cv::Scalar(120, 125, 135));
  }
  put_kv(387, "RX Y/P",  fmt::format("{:+.2f}/{:+.2f}", snap.gs.yaw, snap.gs.pitch), cv::Scalar(210, 220, 230));
  put_kv(406, "TX Y/P",  fmt::format("{:+.2f}/{:+.2f}", snap.cmd_yaw, snap.cmd_pitch), cv::Scalar(110, 240, 130));
  put_kv(425, "MCU OUT", fmt::format("{}B m={} {}", snap.tx_mode ? 29 : 0, snap.tx_mode, snap.build_id.size() > 7 ? snap.build_id.substr(7) : snap.build_id), cv::Scalar(140, 220, 255));
  put_kv(444, "FIRE", snap.fire_window ? "LOCKED | WIN:READY" : "LOCKED | WIN:WAIT",
         snap.fire_window ? cv::Scalar(80, 245, 130) : cv::Scalar(100, 150, 255));

  // 3. Right 3-column interactive sparkline area (G1:GIMBAL + G2:PERF + G3:AIM all visible)
  cv::Mat plot = canvas(cv::Rect(DashboardState::kVidW + DashboardState::kInfoW, 0, DashboardState::kPlotW, DashboardState::kMainH));
  cv::line(
    canvas, cv::Point(DashboardState::kVidW + DashboardState::kInfoW, 0),
    cv::Point(DashboardState::kVidW + DashboardState::kInfoW, DashboardState::kMainH),
    cv::Scalar(50, 55, 65), 1);

  cv::Rect hdr_box(6, 4, DashboardState::kPlotW - 12, 20);
  cv::rectangle(plot, hdr_box, cv::Scalar(34, 40, 50), cv::FILLED);
  cv::rectangle(plot, hdr_box, cv::Scalar(75, 90, 115), 1);
  const int c0 = 6;
  const int c1 = DashboardState::kPlotColW + 4;
  const int c2 = DashboardState::kPlotColW * 2 + 2;
  const int cw = DashboardState::kPlotColW - 8;
  cv::putText(plot, "G1:GIMBAL (R=RX T=TX)", cv::Point(c0 + 4, 18), cv::FONT_HERSHEY_SIMPLEX, 0.34, cv::Scalar(120, 240, 170), 1, cv::LINE_AA);
  cv::putText(plot, "G2:PERF (VISION)",      cv::Point(c1 + 4, 18), cv::FONT_HERSHEY_SIMPLEX, 0.34, cv::Scalar(100, 210, 255), 1, cv::LINE_AA);
  cv::putText(plot, "G3:AIM (TRACK/EKF)",    cv::Point(c2 + 4, 18), cv::FONT_HERSHEY_SIMPLEX, 0.34, cv::Scalar(255, 200, 110), 1, cv::LINE_AA);
  std::string sync_status = fmt::format(
    "{} W{}",
    st.paused ? "PAUSE" : (st.plot_offset > 0 ? fmt::format("H-{}", st.plot_offset) : "LIVE"),
    st.plot_window);
  int sbl = 0;
  cv::Size ssz = cv::getTextSize(sync_status, cv::FONT_HERSHEY_SIMPLEX, 0.35, 1, &sbl);
  cv::putText(
    plot, sync_status, cv::Point(DashboardState::kPlotW - ssz.width - 10, 18),
    cv::FONT_HERSHEY_SIMPLEX, 0.35,
    (st.paused || st.plot_offset > 0) ? cv::Scalar(80, 220, 255) : cv::Scalar(110, 240, 150), 1, cv::LINE_AA);

  // Column 1: G1:GIMBAL
  draw_dual_sparkline(
    plot, cv::Rect(c0, 28, cw, 138), st.rx_yaw_hist, st.tx_yaw_hist,
    st.plot_offset, st.plot_window, 3.0, cv::Scalar(90, 240, 150), cv::Scalar(70, 200, 255),
    "YAW", "R", "T", "d");
  draw_dual_sparkline(
    plot, cv::Rect(c0, 172, cw, 138), st.rx_pitch_hist, st.tx_pitch_hist,
    st.plot_offset, st.plot_window, 2.0, cv::Scalar(255, 190, 80), cv::Scalar(95, 130, 255),
    "PITCH", "R", "T", "d");
  draw_sparkline(
    plot, cv::Rect(c0, 316, cw, 138), st.rx_roll_hist, st.plot_offset,
    st.plot_window, 2.0, false, cv::Scalar(235, 145, 255), "ROLL", "d");

  // Column 2: G2:PERF
  draw_sparkline(plot, cv::Rect(c1, 28,  cw, 138), st.det_hist, st.plot_offset, st.plot_window, 1.0,  false, cv::Scalar(60, 185, 255), "DETECT", "ms");
  draw_sparkline(plot, cv::Rect(c1, 172, cw, 138), st.fps_hist, st.plot_offset, st.plot_window, 15.0, false, cv::Scalar(90, 230, 130), "FPS",    "");
  draw_sparkline(plot, cv::Rect(c1, 316, cw, 138), st.arm_hist, st.plot_offset, st.plot_window, 2.0,  true,  cv::Scalar(255, 155, 65), "ARMORS", "");

  // Column 3: G3:AIM
  draw_sparkline(plot, cv::Rect(c2, 28,  cw, 138), st.pxerr_hist,  st.plot_offset, st.plot_window, 5.0,  true,  cv::Scalar(80, 210, 255),  "PX_ERR",  "px");
  draw_sparkline(plot, cv::Rect(c2, 172, cw, 138), st.yawerr_hist, st.plot_offset, st.plot_window, 2.0,  false, cv::Scalar(120, 245, 160), "YAW_ERR", "d");
  draw_sparkline(plot, cv::Rect(c2, 316, cw, 138), st.ekfw_hist,   st.plot_offset, st.plot_window, 1.0,  false, cv::Scalar(255, 190, 95),  "EKF_W",   "r");

  // 4. Bottom Log Panel with Keyword Filter
  cv::Mat log_panel = canvas(cv::Rect(0, DashboardState::kMainH, DashboardState::kTotalW, DashboardState::kLogH));
  cv::rectangle(log_panel, cv::Rect(0, 0, DashboardState::kTotalW, DashboardState::kLogH), cv::Scalar(12, 14, 18), cv::FILLED);
  cv::line(log_panel, cv::Point(0, 0), cv::Point(DashboardState::kTotalW, 0), cv::Scalar(65, 75, 90), 1);

  // Toolbar (top 26px of log panel)
  cv::rectangle(log_panel, cv::Rect(0, 1, DashboardState::kTotalW, 25), cv::Scalar(24, 28, 35), cv::FILLED);
  cv::line(log_panel, cv::Point(0, 26), cv::Point(DashboardState::kTotalW, 26), cv::Scalar(48, 54, 65), 1);

  // Filter input box
  cv::Rect fbox(8, 4, 270, 19);
  cv::rectangle(
    log_panel, fbox, st.editing_filter ? cv::Scalar(35, 52, 72) : cv::Scalar(16, 19, 24), cv::FILLED);
  cv::rectangle(
    log_panel, fbox, st.editing_filter ? cv::Scalar(90, 210, 255) : cv::Scalar(65, 72, 85), 1);
  std::string ftext = st.editing_filter
                        ? fmt::format("FILTER: {}_", st.log_filter)
                        : fmt::format("FILTER: {}", st.log_filter.empty() ? "(ALL - press /)" : st.log_filter);
  cv::putText(
    log_panel, ftext, cv::Point(fbox.x + 6, fbox.y + 14), cv::FONT_HERSHEY_SIMPLEX, 0.37,
    st.editing_filter ? cv::Scalar(120, 235, 255) : cv::Scalar(200, 210, 225), 1, cv::LINE_AA);

  // Clickable preset filter chips
  static const std::vector<std::pair<std::string, std::string>> kPresets = {
    {"ALL", ""}, {"TIMING", "TIMING"}, {"TARGET", "TARGET"}, {"TX", "TX"},
    {"EKF", "EKF"}, {"WARN", "WARN"}, {"DROP", "DROP"}};
  st.chips.clear();
  int cx = 286;
  for (const auto & pr : kPresets) {
    int cw = static_cast<int>(pr.first.size()) * 7 + 12;
    cv::Rect local_r(cx, 4, cw, 19);
    const bool active = (to_lower_ascii(st.log_filter) == to_lower_ascii(pr.second));
    cv::rectangle(
      log_panel, local_r, active ? cv::Scalar(55, 115, 165) : cv::Scalar(34, 38, 46), cv::FILLED);
    cv::rectangle(
      log_panel, local_r, active ? cv::Scalar(110, 220, 255) : cv::Scalar(62, 68, 80), 1);
    cv::putText(
      log_panel, pr.first, cv::Point(cx + 6, 17), cv::FONT_HERSHEY_SIMPLEX, 0.34,
      active ? cv::Scalar(255, 255, 255) : cv::Scalar(175, 185, 200), 1, cv::LINE_AA);
    st.chips.push_back(DashboardState::ChipBtn{
      cv::Rect(cx, DashboardState::kMainH + 4, cw, 19), pr.first, pr.second});
    cx += cw + 4;
  }

  // Filter logs & render lines
  auto all_logs = g_ui_log.snapshot();
  std::vector<UiLogEntry> filtered;
  filtered.reserve(all_logs.size());
  for (const auto & e : all_logs) {
    if (match_log_filter(e.text, st.log_filter)) filtered.push_back(e);
  }

  // Right side stats & key hints
  std::string hint = fmt::format(
    "{}/{} | [/]filter [c]clear [a/d/drag/wheel]scrub-all-9 [p]pause [r]live", filtered.size(), all_logs.size());
  cv::putText(
    log_panel, hint, cv::Point(cx + 6, 17), cv::FONT_HERSHEY_SIMPLEX, 0.34,
    cv::Scalar(145, 160, 175), 1, cv::LINE_AA);

  constexpr int kMaxLines = 10;
  const int max_scroll = std::max(0, static_cast<int>(filtered.size()) - kMaxLines);
  st.log_scroll = std::clamp(st.log_scroll, 0, max_scroll);
  const int end_i = static_cast<int>(filtered.size()) - st.log_scroll;
  const int start_i = std::max(0, end_i - kMaxLines);

  int ly = 41;
  for (int i = start_i; i < end_i; ++i) {
    std::string line = filtered[i].text;
    if (line.size() > 200) line = line.substr(0, 197) + "...";
    cv::putText(
      log_panel, line, cv::Point(10, ly), cv::FONT_HERSHEY_SIMPLEX, 0.38, filtered[i].color, 1,
      cv::LINE_AA);
    ly += 16;
  }

  if (filtered.empty()) {
    cv::putText(
      log_panel, "(No logs matching filter - press 'c' to clear or '/' to edit)",
      cv::Point(10, 56), cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(115, 125, 140), 1, cv::LINE_AA);
  }

  cv::imshow("sp25_usbcdc_view", canvas);
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  auto yaml = tools::load(config_path);
  bool small_yaw_only = yaml["small_yaw_only"].as<bool>(false);
  bool use_lightbar_only = yaml["use_lightbar_only"].as<bool>(false);
  bool enable_record = yaml["enable_record"].as<bool>(false);
  bool enable_debug_view = yaml["enable_debug_view"].as<bool>(true);
  bool enable_timing_log = yaml["enable_timing_log"].as<bool>(true);
  bool enable_auto_delay = yaml["enable_auto_delay"].as<bool>(true);
  double auto_delay_margin = yaml["auto_delay_margin"].as<double>(0.015);
  double yaml_low_delay = yaml["low_speed_delay_time"].as<double>(0.0);
  double yaml_high_delay = yaml["high_speed_delay_time"].as<double>(0.0);
  std::string enemy_str = yaml["enemy_color"].as<std::string>("blue");
  auto enemy_color = (enemy_str == "red") ? auto_aim::Color::red : auto_aim::Color::blue;

  double lb_threshold = yaml["lightbar_threshold"].as<double>(210);
  double lb_min_len = yaml["lightbar_min_length"].as<double>(28);
  double lb_max_ar = yaml["lightbar_max_armor_ratio"].as<double>(4.0);
  double lb_max_sr = yaml["lightbar_max_side_ratio"].as<double>(1.8);
  double lb_max_ad = yaml["lightbar_max_angle_diff"].as<double>(20.0);
  double lb_max_re = yaml["lightbar_max_rect_err"].as<double>(30.0);
  const double yaw_offset = yaml["yaw_offset"].as<double>(-0.8) / 57.3;
  const double pitch_offset = yaml["pitch_offset"].as<double>(-1.0) / 57.3;

  // Yaw/Pitch anti-shake & rate-limit tuning parameters (defaults match 165fps baseline)
  const double yaw_alpha = std::clamp(yaml["yaw_alpha"].as<double>(0.80), 0.05, 1.0);
  const double yaw_deadzone_rad = std::clamp(yaml["yaw_deadzone_rad"].as<double>(0.004), 0.0, 0.05);
  const double yaw_max_step_rad =
    std::clamp(yaml["yaw_max_step_rad"].as<double>(0.045), 0.005, 0.25);
  const double yaw_vel_lpf = std::clamp(yaml["yaw_vel_lpf"].as<double>(0.45), 0.05, 1.0);
  const double yaw_max_vel = std::clamp(yaml["yaw_max_vel_rad_s"].as<double>(4.0), 0.5, 12.0);
  const double pitch_alpha = std::clamp(yaml["pitch_alpha"].as<double>(0.18), 0.05, 1.0);
  const double pitch_deadzone_rad =
    std::clamp(yaml["pitch_deadzone_rad"].as<double>(0.006), 0.0, 0.05);
  const double pitch_max_step_rad =
    std::clamp(yaml["pitch_max_step_rad"].as<double>(0.010), 0.002, 0.15);
  const double pitch_vel_lpf = std::clamp(yaml["pitch_vel_lpf"].as<double>(0.30), 0.05, 1.0);
  const double pitch_max_vel = std::clamp(yaml["pitch_max_vel_rad_s"].as<double>(1.5), 0.2, 8.0);
  // Variable-speed anti-gyro strategy: low |w| chases plate actively; high |w| locks predicted center
  const double spin_low_w = std::clamp(yaml["spin_low_w"].as<double>(2.2), 0.5, 8.0);
  const double spin_high_w =
    std::max(spin_low_w + 0.5, std::clamp(yaml["spin_high_w"].as<double>(4.2), 1.0, 12.0));
  const double yaw_alpha_high = std::clamp(yaml["yaw_alpha_high"].as<double>(0.35), 0.05, 1.0);
  const double yaw_max_step_high =
    std::clamp(yaml["yaw_max_step_high"].as<double>(0.015), 0.003, 0.15);
  const double high_speed_center_weight =
    std::clamp(yaml["high_speed_center_weight"].as<double>(0.85), 0.0, 1.0);

  tools::Exiter exiter;
  tools::Plotter plotter;
  std::unique_ptr<tools::Recorder> recorder;
  if (enable_record) recorder = std::make_unique<tools::Recorder>();

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  bool use_lightbar_cls = yaml["use_lightbar_cls"].as<bool>(true);
  std::unique_ptr<auto_aim::YOLO> yolo;
  std::unique_ptr<auto_aim::Classifier> classifier;
  if (!use_lightbar_only) {
    yolo = std::make_unique<auto_aim::YOLO>(config_path, false);
  } else if (use_lightbar_cls) {
    classifier = std::make_unique<auto_aim::Classifier>(config_path);
  }
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  struct TimedTarget
  {
    std::optional<auto_aim::Target> target;
    std::chrono::steady_clock::time_point t{};
    uint64_t seq = 0;
    std::vector<std::pair<int, Eigen::Vector3d>> observations;
  };
  tools::ThreadSafeQueue<TimedTarget, true> target_queue(1);
  target_queue.push(TimedTarget{});

  struct CapturedFrame
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t{};
    double capture_ms = 0;
  };
  struct DetectedFrame
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t{};
    double capture_ms = 0;
    double detect_ms = 0;
    double pose_ms = 0;
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    io::GimbalState gs{};
    std::vector<auto_aim::Lightbar> lightbars;
    std::list<auto_aim::Armor> armors;
    PairRejectStats rejects;
  };
  tools::ThreadSafeQueue<CapturedFrame, true> capture_queue(1);
  tools::ThreadSafeQueue<DetectedFrame, true> detect_queue(1);
  std::mutex solver_mutex;
  std::mutex view_mutex;
  std::condition_variable view_cv;
  ViewSnapshot latest_view;
  bool view_ready = false;
  uint64_t view_seq = 0;

  cv::Mat morph_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

  std::atomic<bool> quit = false;
  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};
  std::mutex plan_mutex;
  PlanSnapshot plan_snap;
  std::atomic<double> applied_delay_s{0.0};
  std::atomic<double> last_e2e_ms{0.0};
  std::atomic<int64_t> last_image_ns{0};

  std::string runtime_detail = "n/a";
  bool runtime_ok = true;
#ifdef __linux__
  runtime_ok = runtime_matches_disk(runtime_detail);
#endif
  tools::logger()->info(
    "[USB-CDC] build={} runtime={} match={}", kBuildId, runtime_detail, runtime_ok);
  if (!runtime_ok) {
    tools::logger()->warn(
      "[USB-CDC] running binary does not match the file on disk; do not use this process to judge new code");
  }

  tools::logger()->info(
    "[USB-CDC] small_yaw_only={} use_lightbar_only={} debug_view={} auto_delay={} enemy={} "
    "(thr={:.0f}, minL={:.0f}, ar<{:.1f}, sr<{:.2f}, ad<{:.0f}, re<{:.0f})",
    small_yaw_only, use_lightbar_only, enable_debug_view, enable_auto_delay, enemy_str, lb_threshold,
    lb_min_len, lb_max_ar, lb_max_sr, lb_max_ad, lb_max_re);
  tools::logger()->info(
    "[USB-CDC] ctrl yaw(a={:.2f} dz={:.4f} step={:.4f} lpf={:.2f} vmax={:.1f}) "
    "pitch(a={:.2f} dz={:.4f} step={:.4f} lpf={:.2f} vmax={:.1f}) "
    "spin(w={:.1f}..{:.1f} a_hi={:.2f} step_hi={:.4f} cw={:.2f})",
    yaw_alpha, yaw_deadzone_rad, yaw_max_step_rad, yaw_vel_lpf, yaw_max_vel, pitch_alpha,
    pitch_deadzone_rad, pitch_max_step_rad, pitch_vel_lpf, pitch_max_vel, spin_low_w, spin_high_w,
    yaw_alpha_high, yaw_max_step_high, high_speed_center_weight);

  auto plan_thread = std::thread([&]() {
    double sent_pitch = 0.0;
    double sent_pitch_vel = 0.0;
    double sent_yaw = 0.0;
    double sent_yaw_vel = 0.0;
    bool have_sent_pitch = false;
    bool have_sent_yaw = false;
    int last_aim_id = -1;
    ControlStrategy strategy;
    auto last_send = std::chrono::steady_clock::now();
    auto publish_idle = [&]() {
      strategy.reset();
      last_aim_id = -1;
      have_sent_yaw = false;
      sent_yaw_vel = 0.0;
      std::lock_guard<std::mutex> lock(plan_mutex);
      plan_snap = PlanSnapshot{};
    };
    while (!quit) {
      if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
        auto item = target_queue.front();
        if (!item.target.has_value()) {
          planner.reset();
          have_sent_pitch = false;
          sent_pitch_vel = 0.0;
          publish_idle();
          gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
          std::this_thread::sleep_for(10ms);
          continue;
        }

        const double age_s = tools::delta_time(std::chrono::steady_clock::now(), item.t);
        if (age_s > 0.12) {
          planner.reset();
          have_sent_pitch = false;
          sent_pitch_vel = 0.0;
          publish_idle();
          std::this_thread::sleep_for(10ms);
          continue;
        }

        double delay = applied_delay_s.load();
        planner.set_delay_times(delay, delay);

        auto gs = gimbal.state();
        auto plan = planner.plan(item.target, gs.bullet_speed);

        CtrlInputs ctrl_in;
        ctrl_in.have_target = item.target.has_value();
        ctrl_in.plan_control = plan.control;
        ctrl_in.armor_count = item.target.has_value() ? 1 : 0;
        if (item.target.has_value()) {
          int visible = 0;
          for (const auto & xyza : item.target->armor_xyza_list()) {
            const double facing = std::abs(tools::limit_rad(
              xyza[3] - std::atan2(item.target->ekf_x()[2], item.target->ekf_x()[0])));
            if (facing < 1.2) ++visible;
          }
          ctrl_in.armor_count = std::max(1, visible);
          ctrl_in.yaw_rate = item.target->ekf_x()[7];
          ctrl_in.jumped = item.target->jumped;
        }
        ctrl_in.aim_id = plan.aim_id;
        ctrl_in.last_aim_id = last_aim_id;
        ctrl_in.yaw_err = tools::limit_rad(plan.target_yaw - gs.yaw);
        ctrl_in.pitch_err = plan.target_pitch - gs.pitch;
        const CtrlDecision decision = strategy.decide(ctrl_in);

        io::VisionToGimbal cmd{};
        cmd.head[0] = 'S';
        cmd.head[1] = 'P';
        bool fire = false;
        if (!plan.control || decision.policy == CtrlPolicy::Idle) {
          cmd.mode = SP_CMD_IDLE;
          planner.reset();
          have_sent_pitch = false;
          sent_pitch_vel = 0.0;
          have_sent_yaw = false;
        } else if (small_yaw_only) {
          cmd.mode = fire ? SP_CMD_SMALL_YAW_FIRE : SP_CMD_SMALL_YAW_ONLY;
        } else {
          cmd.mode = fire ? SP_CMD_CTRL_FIRE : SP_CMD_CTRL_NO_FIRE;
        }

        const auto send_now = std::chrono::steady_clock::now();
        double send_dt = tools::delta_time(send_now, last_send);
        if (send_dt < 0.004 || send_dt > 0.050) send_dt = 0.01;
        Eigen::Vector3d box_xyz = Eigen::Vector3d::Zero();
        bool have_box = false;
        if (item.target.has_value() && plan.aim_id >= 0) {
          for (const auto & obs : item.observations) {
            if (obs.first == plan.aim_id) {
              box_xyz = obs.second;
              have_box = true;
              break;
            }
          }
          if (!have_box) {
            const auto xyza_list = item.target->armor_xyza_list();
            if (plan.aim_id < static_cast<int>(xyza_list.size())) {
              box_xyz = xyza_list[plan.aim_id].head<3>();
              have_box = true;
            }
          }
        }

        double box_yaw = plan.target_yaw;
        double box_pitch = plan.target_pitch;
        if (have_box) {
          double bspd = gs.bullet_speed;
          if (bspd < 10.0 || bspd > 30.0) bspd = 24.0;
          const double horiz = box_xyz.head<2>().norm();
          tools::Trajectory bullet_traj(bspd, horiz, box_xyz.z());
          if (!bullet_traj.unsolvable) {
            box_yaw = tools::limit_rad(std::atan2(box_xyz.y(), box_xyz.x()) + yaw_offset);
            box_pitch = -bullet_traj.pitch - pitch_offset;
          }
        }

        // Variable-speed anti-gyro strategy:
        // Low |w| -> actively chase predicted plate (small yaw moves crisply).
        // High |w| -> lock BOTH yaw and pitch onto the fixed center front-plate impact point
        //             (no sawtooth wobble; fire timing gated by plate-arrival window).
        double spin_blend = 0.0;
        double yaw_target = plan.target_yaw;
        double pitch_target = box_pitch;
        bool fire_window = false;
        const char * regime_name = decision.name;
        if (decision.move_yaw && item.target.has_value()) {
          const double abs_w = std::abs(ctrl_in.yaw_rate);
          spin_blend = std::clamp((abs_w - spin_low_w) / (spin_high_w - spin_low_w), 0.0, 1.0);
          if (spin_blend > 0.0) {
            const auto ekf_x = item.target->ekf_x();
            double bspd = gs.bullet_speed;
            if (bspd < 10.0 || bspd > 30.0) bspd = 24.0;
            const double cx0 = ekf_x[0];
            const double cy0 = ekf_x[2];
            const double r_front = std::clamp(ekf_x[8] + 0.5 * ekf_x[9], 0.15, 0.35);
            const double hit_z = ekf_x[4] + 0.5 * ekf_x[10];
            const double hit_horiz0 = std::max(0.25, std::hypot(cx0, cy0) - r_front);
            double t_fly = hit_horiz0 / bspd;
            tools::Trajectory c_traj0(bspd, hit_horiz0, hit_z);
            if (!c_traj0.unsolvable) t_fly = c_traj0.fly_time;
            const double t_lead = t_fly + delay;
            const double pred_cx = cx0 + ekf_x[1] * t_lead;
            const double pred_cy = cy0 + ekf_x[3] * t_lead;
            const double hit_horiz = std::max(0.25, std::hypot(pred_cx, pred_cy) - r_front);
            const double center_yaw = tools::limit_rad(std::atan2(pred_cy, pred_cx) + yaw_offset);
            double center_pitch = plan.target_pitch;
            tools::Trajectory hit_traj(bspd, hit_horiz, hit_z);
            if (!hit_traj.unsolvable) {
              center_pitch = -hit_traj.pitch - pitch_offset;
            }
            const double cw = spin_blend * high_speed_center_weight;
            yaw_target =
              tools::limit_rad(plan.target_yaw + cw * tools::limit_rad(center_yaw - plan.target_yaw));
            pitch_target = box_pitch + cw * (center_pitch - box_pitch);

            // Compute high-speed spin fire timing window (display-only while fire is locked):
            // Ready when any armor will be facing front (|delta| < 14 deg) at impact and gun is aligned (< 2 deg).
            const double pred_center_dir = std::atan2(pred_cy, pred_cx);
            const double pred_a0 = ekf_x[6] + ekf_x[7] * t_lead;
            double min_impact_delta = 1e9;
            for (int k = 0; k < 4; ++k) {
              const double ak = tools::limit_rad(pred_a0 + k * (CV_PI * 0.5));
              min_impact_delta =
                std::min(min_impact_delta, std::abs(tools::limit_rad(ak - pred_center_dir)));
            }
            const double aim_y_err = std::abs(tools::limit_rad(center_yaw - gs.yaw));
            fire_window = (min_impact_delta < 14.0 / 57.3) && (aim_y_err < 2.0 / 57.3);
          } else {
            fire_window = plan.fire && (std::abs(tools::limit_rad(yaw_target - gs.yaw)) < 2.5 / 57.3);
          }
          if (spin_blend < 0.15) regime_name = "FOLLOW_LOW";
          else if (spin_blend > 0.85) regime_name = "CENTER_LOCK";
          else regime_name = "SPIN_BLEND";
        }
        const double eff_yaw_alpha = yaw_alpha + spin_blend * (yaw_alpha_high - yaw_alpha);
        const double eff_yaw_step =
          yaw_max_step_rad + spin_blend * (yaw_max_step_high - yaw_max_step_rad);
        const double eff_yaw_dz = yaw_deadzone_rad + spin_blend * (0.0065 - yaw_deadzone_rad);
        const double eff_pitch_alpha = pitch_alpha + spin_blend * (0.20 - pitch_alpha);
        const double eff_pitch_step = pitch_max_step_rad + spin_blend * (0.008 - pitch_max_step_rad);

        double yaw_cmd = yaw_target;
        double yaw_vel = 0.0;
        double yaw_acc = 0.0;
        if (decision.move_yaw && have_sent_yaw) {
          const double dt_safe = std::max(send_dt, 0.005);
          const double prev_yaw = sent_yaw;
          const double err = tools::limit_rad(yaw_target - prev_yaw);
          if (std::abs(err) < eff_yaw_dz) {
            yaw_cmd = prev_yaw;
            yaw_vel = 0.0;
          } else {
            const double step = std::clamp(err * eff_yaw_alpha, -eff_yaw_step, eff_yaw_step);
            yaw_cmd = tools::limit_rad(prev_yaw + step);
            yaw_vel = std::clamp(
              (1.0 - yaw_vel_lpf) * sent_yaw_vel + yaw_vel_lpf * (step / dt_safe), -yaw_max_vel,
              yaw_max_vel);
          }
        }
        sent_yaw = yaw_cmd;
        sent_yaw_vel = yaw_vel;
        have_sent_yaw = plan.control;
        last_aim_id = plan.aim_id;
        cmd.yaw = static_cast<float>(yaw_cmd);
        cmd.yaw_vel = static_cast<float>(yaw_vel);
        cmd.yaw_acc = static_cast<float>(yaw_acc);
        double pitch_cmd = pitch_target;
        double pitch_vel = 0.0;
        double pitch_acc = 0.0;  // Disable noisy 2nd-order diff feedforward to stop pitch overshoot & big-yaw shake
        if (have_sent_pitch) {
          const double dt_safe = std::max(send_dt, 0.005);
          const double err = pitch_target - sent_pitch;
          if (std::abs(err) < pitch_deadzone_rad) {
            pitch_cmd = sent_pitch;
            pitch_vel = 0.0;
          } else {
            const double step =
              std::clamp(err * eff_pitch_alpha, -eff_pitch_step, eff_pitch_step);
            pitch_cmd = sent_pitch + step;
            pitch_vel = std::clamp(
              (1.0 - pitch_vel_lpf) * sent_pitch_vel + pitch_vel_lpf * (step / dt_safe),
              -pitch_max_vel, pitch_max_vel);
          }
        }
        sent_pitch = pitch_cmd;
        sent_pitch_vel = pitch_vel;
        have_sent_pitch = plan.control;
        last_send = send_now;
        cmd.pitch = static_cast<float>(pitch_cmd);
        cmd.pitch_vel = static_cast<float>(pitch_vel);
        cmd.pitch_acc = static_cast<float>(pitch_acc);
        gimbal.send(cmd);

        PlanSnapshot next;
        next.seq = item.seq;
        next.tx_mode = cmd.mode;
        next.cmd_yaw = static_cast<float>(yaw_cmd);
        next.cmd_pitch = static_cast<float>(pitch_cmd);
        next.ctrl_name = regime_name;
        next.fire_window = fire_window;
        next.cmd_pitch_vel = static_cast<float>(pitch_vel);
        next.cmd_pitch_acc = static_cast<float>(pitch_acc);
        next.ref_yaw = static_cast<float>(box_yaw);
        next.ref_pitch = static_cast<float>(box_pitch);
        next.plan_id = plan.aim_id;
        next.send_dt = send_dt;
        next.yaw_err = tools::limit_rad(box_yaw - gs.yaw);
        {
          std::lock_guard<std::mutex> lock(plan_mutex);
          plan_snap = std::move(next);
        }

        last_e2e_ms.store(tools::delta_time(std::chrono::steady_clock::now(), item.t) * 1e3);
        std::this_thread::sleep_for(10ms);
      } else {
        planner.reset();
        have_sent_pitch = false;
        sent_pitch_vel = 0.0;
        publish_idle();
        std::this_thread::sleep_for(20ms);
      }
    }
  });

  double fps = 0.0;
  double smooth_e2e_ms = 0.0;
  std::atomic<double> last_draw_ms_atomic{0.0};

  auto capture_thread = std::thread([&]() {
    while (!quit && !exiter.exit()) {
      const auto capture_start = std::chrono::steady_clock::now();
      cv::Mat img;
      std::chrono::steady_clock::time_point t;
      camera.read(img, t);
      if (img.empty()) continue;
      CapturedFrame frame;
      frame.img = img;
      frame.t = t;
      frame.capture_ms = tools::delta_time(std::chrono::steady_clock::now(), capture_start) * 1e3;
      last_image_ns.store(
        std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
      capture_queue.push(std::move(frame));
    }
    capture_queue.push(CapturedFrame{});
  });

  auto detect_thread = std::thread([&]() {
    auto_aim::ArmorName last_valid_name = auto_aim::ArmorName::three;
    auto last_valid_name_ts = std::chrono::steady_clock::now();
    bool have_valid_name = false;
    while (!quit && !exiter.exit()) {
      CapturedFrame frame = capture_queue.pop();
      if (frame.img.empty()) break;
      const auto detect_start = std::chrono::steady_clock::now();
      DetectedFrame detected;
      detected.img = std::move(frame.img);
      detected.t = frame.t;
      detected.capture_ms = frame.capture_ms;
      if (use_lightbar_only) {
        detected.armors = detect_lightbar_pairs(
          detected.img, morph_kernel, enemy_color, lb_threshold, lb_min_len, lb_max_ar, lb_max_sr,
          lb_max_ad, lb_max_re, detected.lightbars, detected.rejects);
        if (classifier) {
          const cv::Point2f dst_pts[4] = {{0.f, 0.f}, {31.f, 0.f}, {31.f, 31.f}, {0.f, 31.f}};
          for (auto & armor : detected.armors) {
            // 4-point perspective warp to upright 32x32 patch (matches tiny_resnet training layout)
            // Extend vertically along each lightbar axis, trim slightly inward to reduce LED bloom
            auto l2r = armor.right.center - armor.left.center;
            auto trim = l2r * 0.08f;
            cv::Point2f src_pts[4] = {
              armor.left.center - armor.left.top2bottom * 1.1f + trim,
              armor.right.center - armor.right.top2bottom * 1.1f - trim,
              armor.right.center + armor.right.top2bottom * 1.1f - trim,
              armor.left.center + armor.left.top2bottom * 1.1f + trim,
            };
            cv::Mat M = cv::getPerspectiveTransform(src_pts, dst_pts);
            cv::Mat warp;
            cv::warpPerspective(detected.img, warp, M, cv::Size(32, 32));
            armor.pattern = warp;
            classifier->classify(armor);
            if (armor.name != auto_aim::ArmorName::not_armor && armor.confidence >= 0.50) {
              last_valid_name = armor.name;
              last_valid_name_ts = frame.t;
              have_valid_name = true;
            } else if (
              armor.name == auto_aim::ArmorName::not_armor && have_valid_name &&
              tools::delta_time(frame.t, last_valid_name_ts) <= 2.0) {
              // Prevent oblique-view classifier flicker into not_armor from breaking tracker/EKF continuity
              armor.name = last_valid_name;
            }
          }
          if (detected.armors.size() > 2) {
            detected.armors.sort([](const auto_aim::Armor & a, const auto_aim::Armor & b) {
              const bool a_ok = (a.name != auto_aim::ArmorName::not_armor);
              const bool b_ok = (b.name != auto_aim::ArmorName::not_armor);
              if (a_ok != b_ok) return a_ok;
              return a.confidence > b.confidence;
            });
            while (detected.armors.size() > 2) detected.armors.pop_back();
          }
        }
      } else {
        detected.armors = yolo->detect(detected.img);
      }
      detected.detect_ms = tools::delta_time(std::chrono::steady_clock::now(), detect_start) * 1e3;
      detect_queue.push(std::move(detected));
    }
    detect_queue.push(DetectedFrame{});
  });

  std::thread draw_thread;
  if (enable_debug_view) {
    draw_thread = std::thread([&]() {
      auto_aim::Solver draw_solver(config_path);
      DashboardState dash;
      if (const char * env_f = std::getenv("SP25_LOG_FILTER"); env_f && *env_f) {
        dash.log_filter = env_f;
      }
      cv::namedWindow("sp25_usbcdc_view", cv::WINDOW_AUTOSIZE);
      cv::setMouseCallback("sp25_usbcdc_view", on_dashboard_mouse, &dash);
      g_ui_log.push("SYS", fmt::format("Dashboard ready build={} (press / to filter logs)", kBuildId), cv::Scalar(120, 220, 255));

      static const std::vector<std::string> kPresetFilters = {
        "", "TIMING", "TARGET", "TX", "EKF", "WARN", "DROP"};

      uint64_t drawn_seq = 0;
      ViewSnapshot last_snap;
      bool have_snap = false;
      while (!quit && !exiter.exit()) {
        bool got_new = false;
        {
          std::unique_lock<std::mutex> lock(view_mutex);
          view_cv.wait_for(lock, 25ms, [&] { return quit.load() || view_seq != drawn_seq; });
          if (quit || exiter.exit()) break;
          if (view_ready && view_seq != drawn_seq) {
            last_snap = latest_view;
            drawn_seq = view_seq;
            have_snap = true;
            got_new = true;
          }
        }
        if (have_snap) {
          const auto draw_start = std::chrono::steady_clock::now();
          draw_debug_view(last_snap, draw_solver, gimbal.str(last_snap.mode), dash);
          if (got_new) {
            last_draw_ms_atomic.store(
              tools::delta_time(std::chrono::steady_clock::now(), draw_start) * 1e3);
          }
        }
        int key = cv::waitKey(1);
        if (key < 0) continue;
        key &= 0xFF;
        if (dash.editing_filter) {
          if (key == 27 || key == 13 || key == 10) {
            dash.editing_filter = false;
          } else if (key == 8 || key == 127) {
            if (!dash.log_filter.empty()) dash.log_filter.pop_back();
            dash.log_scroll = 0;
          } else if (key >= 32 && key <= 126) {
            dash.log_filter.push_back(static_cast<char>(key));
            dash.log_scroll = 0;
          }
          continue;
        }
        if (key == 'q') {
          quit = true;
          view_cv.notify_all();
          break;
        } else if (key == '/') {
          dash.editing_filter = true;
        } else if (key == 'c') {
          dash.log_filter.clear();
          dash.log_scroll = 0;
        } else if (key == 'f') {
          dash.preset_idx = (dash.preset_idx + 1) % static_cast<int>(kPresetFilters.size());
          dash.log_filter = kPresetFilters[dash.preset_idx];
          dash.log_scroll = 0;
        } else if (key == 'g') {
          dash.plot_group = (dash.plot_group + 1) % 3;
        } else if (key == 'p') {
          dash.paused = !dash.paused;
        } else if (key == 'r') {
          dash.paused = false;
          dash.plot_offset = 0;
          dash.log_scroll = 0;
        } else if (key == 'a' || key == '[') {
          dash.plot_offset += 10;
          dash.clamp_plot();
        } else if (key == 'd' || key == ']') {
          dash.plot_offset -= 10;
          dash.clamp_plot();
        } else if (key == '-') {
          dash.plot_window += 15;
          dash.clamp_plot();
        } else if (key == '=' || key == '+') {
          dash.plot_window -= 15;
          dash.clamp_plot();
        }
      }
    });
  }

  auto last_loop = std::chrono::steady_clock::now();
  auto last_log = last_loop;
  uint64_t frame_seq = 0;

  while (!quit && !exiter.exit()) {
    DetectedFrame detected = detect_queue.pop();
    if (detected.img.empty()) break;
    const auto track_start = std::chrono::steady_clock::now();

    mode = gimbal.mode();
    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      g_ui_log.push("MODE", fmt::format("Switch to {}", gimbal.str(mode)), cv::Scalar(110, 235, 255));
      last_mode = mode.load();
    }

    const auto pose_start = std::chrono::steady_clock::now();
    auto q = gimbal.latest_q();
    auto gs = gimbal.state();
    detected.pose_ms = tools::delta_time(std::chrono::steady_clock::now(), pose_start) * 1e3;
    const auto after_pose = std::chrono::steady_clock::now();
    if (recorder) recorder->record(detected.img, q, detected.t);

    std::list<auto_aim::Target> targets;
    ++frame_seq;
    {
      std::lock_guard<std::mutex> lock(solver_mutex);
      solver.set_R_gimbal2world(q);
      if (mode.load() == io::GimbalMode::AUTO_AIM) {
        targets = tracker.track(detected.armors, detected.t);
      }
    }

    if (mode.load() == io::GimbalMode::AUTO_AIM) {
      TimedTarget item;
      item.t = detected.t;
      item.seq = frame_seq;
      if (!targets.empty()) item.target = targets.front();
      for (const auto & armor : detected.armors) {
        if (armor.id >= 0) item.observations.emplace_back(armor.id, armor.xyz_in_world);
      }
      target_queue.push(item);
    } else {
      target_queue.clear();
      target_queue.push(TimedTarget{});
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
    }
    const auto after_track = std::chrono::steady_clock::now();

    double px_err = -1.0;
    double px_dx = 0.0;
    double px_dy = 0.0;
    int obs_id = targets.empty() ? -1 : targets.front().last_id;
    if (!targets.empty() && !detected.armors.empty() && obs_id >= 0) {
      auto xyza_list = targets.front().armor_xyza_list();
      if (obs_id < static_cast<int>(xyza_list.size())) {
        const auto & xyza = xyza_list[obs_id];
        std::vector<cv::Point2f> pts;
        {
          std::lock_guard<std::mutex> lock(solver_mutex);
          pts = solver.reproject_armor(
            xyza.head<3>(), xyza[3], targets.front().armor_type, targets.front().name);
        }
        if (pts.size() == 4) {
          cv::Point2f model_c(0.f, 0.f);
          for (const auto & p : pts) model_c += p;
          model_c *= 0.25f;
          const auto_aim::Armor * matched = nullptr;
          for (const auto & armor : detected.armors) {
            if (armor.id == obs_id) {
              matched = &armor;
              break;
            }
          }
          if (matched != nullptr) {
            px_dx = model_c.x - matched->center.x;
            px_dy = model_c.y - matched->center.y;
            px_err = cv::norm(matched->center - model_c);
          }
        }
      }
    }

    double e2e_ms = last_e2e_ms.load();
    if (e2e_ms > 0.0) smooth_e2e_ms = (smooth_e2e_ms == 0.0) ? e2e_ms : 0.9 * smooth_e2e_ms + 0.1 * e2e_ms;

    double delay_s = 0.0;
    if (yaml_low_delay > 0.0 || yaml_high_delay > 0.0) {
      delay_s = std::max(yaml_low_delay, yaml_high_delay);
    } else if (enable_auto_delay) {
      delay_s = auto_delay_margin;
      if (smooth_e2e_ms > 0.0) delay_s = std::clamp(smooth_e2e_ms / 1e3 * 0.35 + auto_delay_margin, 0.015, 0.080);
    }
    applied_delay_s.store(delay_s);

    auto loop_now = std::chrono::steady_clock::now();
    double loop_dt = tools::delta_time(loop_now, last_loop);
    last_loop = loop_now;
    if (loop_dt > 0.0) {
      double inst_fps = 1.0 / loop_dt;
      fps = (fps == 0.0) ? inst_fps : 0.9 * fps + 0.1 * inst_fps;
    }

    TimingStats timing;
    timing.capture_ms = detected.capture_ms;
    timing.pose_ms = detected.pose_ms;
    timing.detect_ms = detected.detect_ms;
    timing.track_ms = tools::delta_time(after_track, after_pose) * 1e3;
    timing.ctrl_ms = tools::delta_time(after_track, track_start) * 1e3;
    timing.draw_ms = last_draw_ms_atomic.load();
    timing.e2e_ms = e2e_ms;
    timing.delay_s = delay_s;

    static auto last_draw_ts = std::chrono::steady_clock::now();
    const bool do_draw = enable_debug_view && (tools::delta_time(std::chrono::steady_clock::now(), last_draw_ts) >= 0.033);
    if (do_draw) {
      last_draw_ts = std::chrono::steady_clock::now();
      ViewSnapshot snap;
      snap.img = detected.img;
      snap.lightbars = detected.lightbars;
      snap.armors = detected.armors;
      snap.targets = targets;
      snap.q = q;
      snap.gs = gs;
      snap.mode = mode.load();
      snap.fps = fps;
      snap.timing = timing;
      snap.rejects = detected.rejects;
      snap.use_lightbar_only = use_lightbar_only;
      PlanSnapshot plan_copy;
      {
        std::lock_guard<std::mutex> lock(plan_mutex);
        plan_copy = plan_snap;
      }
      snap.tx_mode = plan_copy.tx_mode;
      snap.cmd_yaw = plan_copy.cmd_yaw;
      snap.cmd_pitch = plan_copy.cmd_pitch;
      snap.ref_yaw = plan_copy.ref_yaw;
      snap.ref_pitch = plan_copy.ref_pitch;
      snap.obs_id = obs_id;
      snap.plan_id = plan_copy.plan_id;
      snap.yaw_err = plan_copy.yaw_err;
      snap.ctrl_name = plan_copy.ctrl_name;
      snap.fire_window = plan_copy.fire_window;
      snap.px_dx = px_dx;
      snap.px_dy = px_dy;
      snap.seq = frame_seq;
      snap.plan_seq = plan_copy.seq;
      snap.pred_xyza = plan_copy.pred_xyza;
      snap.build_id = kBuildId;
      snap.runtime_ok = runtime_ok;
      {
        std::lock_guard<std::mutex> lock(view_mutex);
        latest_view = std::move(snap);
        view_ready = true;
        ++view_seq;
      }
      view_cv.notify_one();
    }

    // Event-driven UI logs (TARGET / DROP / WARN / TX / EKF)
    static bool prev_has_tgt = false;
    static int prev_tgt_id = -1;
    static auto last_tx_log = std::chrono::steady_clock::now();
    static auto last_warn_log = std::chrono::steady_clock::now();
    const bool has_tgt = !targets.empty();
    if (has_tgt && (!prev_has_tgt || obs_id != prev_tgt_id)) {
      std::string cls_s = "none";
      double conf = 0.0;
      double rng = 0.0;
      if (!detected.armors.empty()) {
        const auto & a = detected.armors.front();
        cls_s = fmt::format("{} {}", auto_aim::COLORS[a.color], auto_aim::ARMOR_NAMES[a.name]);
        conf = a.confidence * 100.0;
        rng = a.xyz_in_gimbal.norm();
      }
      g_ui_log.push(
        "TARGET",
        fmt::format("{} id={} conf={:.0f}% dist={:.2f}m armors={}", cls_s, obs_id, conf, rng, detected.armors.size()),
        cv::Scalar(100, 240, 140));
    } else if (!has_tgt && prev_has_tgt) {
      g_ui_log.push(
        "DROP",
        fmt::format("Target lost (LB={} Armors={})", detected.lightbars.size(), detected.armors.size()),
        cv::Scalar(90, 145, 255));
    }
    prev_has_tgt = has_tgt;
    prev_tgt_id = obs_id;

    if (tools::delta_time(loop_now, last_warn_log) >= 0.5) {
      if (px_err > 15.0) {
        g_ui_log.push("WARN", fmt::format("High reprojection px_err={:.1f}px (dx={:+.1f} dy={:+.1f})", px_err, px_dx, px_dy), cv::Scalar(80, 165, 255));
        last_warn_log = loop_now;
      } else if (timing.detect_ms > 8.0) {
        g_ui_log.push("WARN", fmt::format("Detect latency spike {:.1f}ms (LB={})", timing.detect_ms, detected.lightbars.size()), cv::Scalar(80, 165, 255));
        last_warn_log = loop_now;
      }
    }

    if (tools::delta_time(loop_now, last_tx_log) >= 0.5) {
      PlanSnapshot pcopy;
      {
        std::lock_guard<std::mutex> lock(plan_mutex);
        pcopy = plan_snap;
      }
      g_ui_log.push(
        "TX",
        fmt::format(
          "mode={} ctrl={} rx=({:+.2f},{:+.2f}) tx=({:+.2f},{:+.2f}) yaw_err={:+.2f}deg",
          pcopy.tx_mode, pcopy.ctrl_name, gs.yaw, gs.pitch, pcopy.cmd_yaw, pcopy.cmd_pitch,
          pcopy.yaw_err * 57.2957795),
        cv::Scalar(130, 235, 195));
      last_tx_log = loop_now;
    }

    if (enable_timing_log && tools::delta_time(loop_now, last_log) >= 1.0) {
      const auto outliers = tracker.take_outlier_rejects();
      tools::logger()->info(
        "[timing] fps={:.1f} cap={:.1f} pose={:.1f} det={:.1f} trk={:.1f} ctrl={:.1f} draw={:.1f} "
        "e2e={:.1f}ms delay={:.0f}ms LB={} Armors={} Tgt={} px_err={:.1f} dx={:.1f} dy={:.1f} "
        "out={} reject(a/m/r/s/e/y/d/o/n)={}/{}/{}/{}/{}/{}/{}/{}/{} build={} async=1",
        fps, timing.capture_ms, timing.pose_ms, timing.detect_ms, timing.track_ms, timing.ctrl_ms,
        timing.draw_ms, timing.e2e_ms, delay_s * 1e3, detected.lightbars.size(), detected.armors.size(),
        targets.size(), px_err, px_dx, px_dy, outliers, detected.rejects.angle,
        detected.rejects.middle, detected.rejects.ratio, detected.rejects.side, detected.rejects.rect,
        detected.rejects.ydiff, detected.rejects.dup, detected.rejects.overlap, detected.rejects.span,
        kBuildId);
      g_ui_log.push(
        "TIMING",
        fmt::format(
          "fps={:.1f} det={:.1f}ms e2e={:.1f}ms dly={:.0f}ms LB={} A={} T={} err={:.1f}px out={}",
          fps, timing.detect_ms, timing.e2e_ms, delay_s * 1e3, detected.lightbars.size(),
          detected.armors.size(), targets.size(), px_err, outliers),
        cv::Scalar(205, 212, 222));
      if (!targets.empty()) {
        auto ex = targets.front().ekf_x();
        g_ui_log.push(
          "EKF",
          fmt::format(
            "r={:.3f}m w={:+.2f}rad/s xyz=({:+.2f},{:+.2f},{:+.2f}) id={}",
            ex[8], ex[7], ex[0], ex[2], ex[4], obs_id),
          cv::Scalar(255, 235, 130));
      }
      last_log = loop_now;
    }
  }

  quit = true;
  view_cv.notify_all();
  capture_queue.push(CapturedFrame{});
  detect_queue.push(DetectedFrame{});
  if (capture_thread.joinable()) capture_thread.join();
  if (detect_thread.joinable()) detect_thread.join();
  if (draw_thread.joinable()) draw_thread.join();
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  return 0;
}
