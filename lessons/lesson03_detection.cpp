#include "lessons.hpp"
#include "lightbar_refine.hpp"
#include "pose_inference.hpp"
#include "hybrid_classifier.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/dnn.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace training {
namespace {
DetectionOptions detection_options{};

struct LightBar {
  cv::Point2f center;
  cv::Point2f top;
  cv::Point2f bottom;
  float length;
  cv::Point2f direction;
  int color;
};

struct ArmorCandidate {
  Armor armor;
  std::size_t left;
  std::size_t right;
};

// "运行时实际生效"的那份 YAML。main() 的 argv[1] 才是权威来源（bench.py 会把
// configs/simulation.yaml 复制到 out/simulation.yaml 再传进来），而检测层拿不到
// argc/argv，因此从 /proc/self/cmdline 读回。任何一步失败都退回仓库默认路径。
std::string runtime_config_path() {
  if (const char* explicit_path = std::getenv("RM_CONFIG")) {
    if (*explicit_path) return explicit_path;
  }
#if defined(__linux__)
  {
    std::ifstream stream("/proc/self/cmdline", std::ios::binary);
    std::string argument;
    int index = 0;
    while (std::getline(stream, argument, '\0')) {
      if (index++ == 1 && !argument.empty()) return argument;
    }
  }
#endif
  for (const char* fallback : {"configs/simulation.yaml", "../configs/simulation.yaml"}) {
    if (std::ifstream(fallback).good()) return fallback;
  }
  return {};
}

bool parse_switch(const std::string& value) {
  return value == "1" || value == "true" || value == "on" || value == "yes";
}

// 灯条端点亚像素精修的开关：环境变量优先（现场 A/B 可即时回退），其次
// configs/simulation.yaml 的 detection.lightbar_subpixel。缺省关闭。
LightBarRefineOptions resolve_lightbar_refine_options() {
  LightBarRefineOptions options;
  if (const char* enabled = std::getenv("RM_LIGHTBAR_SUBPIXEL")) {
    options.enabled = parse_switch(enabled);
    return options;
  }
  const std::string path = runtime_config_path();
  if (!path.empty()) {
    try {
      const YAML::Node root = YAML::LoadFile(path);
      const YAML::Node detection = root["detection"];
      if (detection && detection["lightbar_subpixel"])
        options.enabled = detection["lightbar_subpixel"].as<bool>();
    } catch (const std::exception&) {
      // 配置缺 detection 段/文件不可读都只是"不开启"；检测链路不能因此启动失败。
      options.enabled = false;
    }
  }
  return options;
}

const LightBarRefineOptions& lightbar_refine_options() {
  static const LightBarRefineOptions options = resolve_lightbar_refine_options();
  return options;
}

// 粘连灯条再分割开关：环境变量优先，其次 configs/simulation.yaml 的
// detection.split_merged_bars。默认关闭（关闭时检测输出与旧路径逐位一致）。
bool resolve_split_merged_bars() {
  if (const char* enabled = std::getenv("RM_SPLIT_MERGED")) return parse_switch(enabled);
  const std::string path = runtime_config_path();
  if (!path.empty()) {
    try {
      const YAML::Node root = YAML::LoadFile(path);
      const YAML::Node detection = root["detection"];
      if (detection && detection["split_merged_bars"])
        return detection["split_merged_bars"].as<bool>();
    } catch (const std::exception&) {
      return false;
    }
  }
  return false;
}

// 粘连灯条只出现在**旋转靶侧视**时（同一块贴边板的两条灯条被辉光粘住）；静止/平移
// 靶的正面板不会产生这种块。为了避免在平移靶的侧面板上误触发，这里再加一道
// "整车旋转模型有效"的运行时提示：处理器每帧根据 tracking 的 rotation 状态设置。
bool g_rotation_split_hint = true;
// D（全局最优配对）的运行时提示：生产链路只在旋转靶上置 true（见 set_global_pairing_hint）。
bool g_global_pairing_hint = true;

bool split_merged_bars_enabled() {
  static const bool enabled = resolve_split_merged_bars();
  return enabled && g_rotation_split_hint;
}

// ---- A 方案：粘连灯条分割 v2（默认开启；RM_SPLIT_MERGED_V2=0 回退旧的固定高阈值法）
bool split_merged_v2_enabled() {
  static const bool enabled = [] {
    const char* value = std::getenv("RM_SPLIT_MERGED_V2");
    return value == nullptr ? true : parse_switch(value);
  }();
  return enabled;
}

// ---- B 方案：局部对比度自适应阈值（默认关闭，RM_LOCAL_THRESHOLD=1 打开）
bool local_threshold_enabled() {
  static const bool enabled = [] {
    const char* value = std::getenv("RM_LOCAL_THRESHOLD");
    return value == nullptr ? false : parse_switch(value);
  }();
  return enabled;
}

double local_threshold_value() {
  static const double value = [] {
    const char* raw = std::getenv("RM_LOCAL_THRESHOLD_VALUE");
    const double parsed = raw ? std::atof(raw) : 30.0;
    return std::isfinite(parsed) && parsed >= 5.0 && parsed <= 120.0 ? parsed : 30.0;
  }();
  return value;
}

double local_threshold_floor() {
  static const double value = [] {
    const char* raw = std::getenv("RM_LOCAL_THRESHOLD_FLOOR");
    const double parsed = raw ? std::atof(raw) : 45.0;
    return std::isfinite(parsed) && parsed >= 0.0 && parsed <= 200.0 ? parsed : 45.0;
  }();
  return value;
}

// ---- B-fast v2：低延迟局部阈值（默认关闭，RM_LOCAL_THRESHOLD_FAST=1 打开）----
//
// 设计（与慢版 B 的区别）：
//   1) 两级触发：严格路径（阈值 70）先跑；**只有严格路径为空**才进入本路径，
//      正常帧零额外开销；
//   2) 背景估计用 0.5x 降采样 + 11x11 box blur（等效全分辨率 ~22px 均值背景），
//      比两幅 1440x1080 的 21x21 中值快一个量级；
//   3) 候选门控：优先只用"上一帧接受检测框"扩张出来的 ROI（丢跟踪时自然跟住上一目标），
//      没有历史框（首帧/长时丢失）才回退整帧；弱候选被 ROI 结构性限制在预测板附近，
//      避免进入跟踪关联；
//   4) 只输出 ROI 内且四角在 ROI 内收缩 1px 的候选。
bool fast_local_threshold_enabled() {
  static const bool enabled = [] {
    const char* value = std::getenv("RM_LOCAL_THRESHOLD_FAST");
    return value == nullptr ? false : parse_switch(value);
  }();
  return enabled;
}

double fast_local_value() {
  static const double value = [] {
    const char* raw = std::getenv("RM_LOCAL_THRESHOLD_FAST_VALUE");
    const double parsed = raw ? std::atof(raw) : 26.0;
    return std::isfinite(parsed) && parsed >= 5.0 && parsed <= 120.0 ? parsed : 26.0;
  }();
  return value;
}

double fast_local_floor() {
  static const double value = [] {
    const char* raw = std::getenv("RM_LOCAL_THRESHOLD_FAST_FLOOR");
    const double parsed = raw ? std::atof(raw) : 42.0;
    return std::isfinite(parsed) && parsed >= 0.0 && parsed <= 200.0 ? parsed : 42.0;
  }();
  return value;
}

int fast_local_max_gap() {
  static const int value = [] {
    const char* raw = std::getenv("RM_LOCAL_THRESHOLD_FAST_MAX_GAP");
    const int parsed = raw ? std::atoi(raw) : 30;
    return parsed >= 1 && parsed <= 300 ? parsed : 30;
  }();
  return value;
}

// 离线/闭环路径诊断：RM_DET_LAB_TRACE=<path> 时每次 detect_opencv 追加一行 JSON。
// 默认不设置，生产路径零开销；用于把逐帧耗时拆成"严格路径命中帧 / 触发 B-fast 帧"。
struct DetectionTrace {
  std::ofstream stream;
  std::uint64_t call = 0;
  DetectionTrace() {
    const char* path = std::getenv("RM_DET_LAB_TRACE");
    if (path && *path) stream.open(path, std::ios::app);
  }
  void write(const char* path, std::size_t strict, std::size_t fast, double roi_fraction) {
    if (!stream.is_open()) return;
    stream << "{\"call\":" << call << ",\"path\":\"" << path << "\",\"strict\":"
           << strict << ",\"fast\":" << fast << ",\"roi\":" << roi_fraction << "}\n";
    ++call;
  }
};
DetectionTrace& detection_trace() {
  static DetectionTrace trace;
  return trace;
}

// 检测层内部"上一帧接受检测"记忆：B-fast 的 ROI 门控用。
struct LastDetectionMemory {
  std::vector<cv::Rect2f> boxes;
  int last_call = -1;
};
LastDetectionMemory& last_detection_memory() {
  static LastDetectionMemory memory;
  return memory;
}

int& detection_call_counter() {
  static int counter = 0;
  return counter;
}

void remember_detections(const std::vector<Armor>& armors) {
  auto& memory = last_detection_memory();
  memory.boxes.clear();
  for (const auto& armor : armors) {
    float min_x = armor.corners[0].x, max_x = armor.corners[0].x;
    float min_y = armor.corners[0].y, max_y = armor.corners[0].y;
    for (const auto& corner : armor.corners) {
      min_x = std::min(min_x, corner.x);
      max_x = std::max(max_x, corner.x);
      min_y = std::min(min_y, corner.y);
      max_y = std::max(max_y, corner.y);
    }
    const float width = std::max(4.0f, max_x - min_x);
    const float height = std::max(4.0f, max_y - min_y);
    memory.boxes.emplace_back(min_x - 0.5f * width, min_y - 0.6f * height,
                              2.0f * width, 2.2f * height);
    if (memory.boxes.size() >= 3) break;
  }
  memory.last_call = detection_call_counter();
}

cv::Rect fast_local_roi(const cv::Size& size, float* fraction) {
  auto& memory = last_detection_memory();
  const int gap = detection_call_counter() - memory.last_call;
  *fraction = 1.0f;
  if (memory.boxes.empty() || memory.last_call < 0 || gap > fast_local_max_gap()) {
    memory.boxes.clear();
    return cv::Rect(0, 0, size.width, size.height);
  }
  // 跟踪空档越长，预测框扩张越大（板在旋转/平移）。
  const float grow = 14.0f + 3.0f * static_cast<float>(std::min(gap, 30));
  float min_x = 1e9f, min_y = 1e9f, max_x = -1e9f, max_y = -1e9f;
  for (const auto& box : memory.boxes) {
    min_x = std::min(min_x, box.x - grow);
    min_y = std::min(min_y, box.y - grow);
    max_x = std::max(max_x, box.x + box.width + grow);
    max_y = std::max(max_y, box.y + box.height + grow);
  }
  cv::Rect roi(cvRound(min_x), cvRound(min_y), cvRound(max_x - min_x), cvRound(max_y - min_y));
  roi &= cv::Rect(0, 0, size.width, size.height);
  *fraction = static_cast<float>(roi.area()) /
              static_cast<float>(std::max(1, size.width * size.height));
  if (roi.width < 24 || roi.height < 16 || *fraction > 0.60f)
    return cv::Rect(0, 0, size.width, size.height);
  return roi;
}

// ---- D 方案：全局最优配对（默认开启，RM_PAIR_GLOBAL=0 可回退）
// 闭环 A/B（2026-11-30，opencv 旋转 2×2 attempts，同二进制仅切 env）：
//   cand best/mean 73.05/71.04、命中率 94.08%、std 1.42
//   → pair best/mean 79.40/77.84、命中率 99.68%、std 1.21，Δbest +6.34、Δmean +6.80
//   （两轮一致 +6.45/+6.34）。远静止 hint=false → 与旧路径逐项相同（Δbest −0.01~+0.03），
//   说明运行时提示把"只对旋转帧生效"做成了结构性无回归。
bool global_pairing_enabled() {
  static const bool env_enabled = [] {
    const char* value = std::getenv("RM_PAIR_GLOBAL");
    return value == nullptr ? true : parse_switch(value);
  }();
  // 总闸 = env（默认开） && 运行时提示（旋转靶才开；静止/平移完全走旧贪心配对）。
  return env_enabled && g_global_pairing_hint;
}

// 全局配对的最小对置信度：低于该值的候选对不值得占用灯条（默认 0.45）。
float global_pairing_min_confidence() {
  static const float value = [] {
    const char* raw = std::getenv("RM_PAIR_GLOBAL_MIN_CONF");
    const double parsed = raw ? std::atof(raw) : 0.45;
    return std::isfinite(parsed) && parsed >= 0.0 && parsed <= 1.0
               ? static_cast<float>(parsed) : 0.45f;
  }();
  return value;
}

// ---- D 方案：最大权匹配（小规模子集 DP，n<=18 精确；更多灯条回退贪心）----
// 候选对已经过全部几何门限；这里只在"互斥"约束下选总置信度最大的一组对，
// 避免贪心排序把高置信度候选互相堵死。灯条数超过 18 时退化为旧贪心。
std::vector<Armor> select_pairs_global(const std::vector<LightBar>& lights,
                                       const std::vector<ArmorCandidate>& candidates) {
  constexpr std::size_t kMaxExactLights = 18;
  const std::size_t n = lights.size();
  std::vector<std::vector<std::pair<int, float>>> adjacency(n);
  const float min_confidence = global_pairing_min_confidence();
  for (const auto& candidate : candidates) {
    const float score = static_cast<float>(candidate.armor.confidence) - min_confidence;
    if (score <= 0.0f) continue;
    adjacency[candidate.left].push_back({static_cast<int>(candidate.right), score});
  }
  if (n == 0 || n > kMaxExactLights) {
    // 回退：按置信度贪心（与旧行为一致的确定性顺序）。
    std::vector<ArmorCandidate> sorted = candidates;
    std::sort(sorted.begin(), sorted.end(), [](const ArmorCandidate& a, const ArmorCandidate& b) {
      return a.armor.confidence > b.armor.confidence;
    });
    std::vector<bool> used(n, false);
    std::vector<Armor> armors;
    for (const auto& candidate : sorted) {
      if (used[candidate.left] || used[candidate.right]) continue;
      used[candidate.left] = used[candidate.right] = true;
      armors.push_back(candidate.armor);
    }
    return armors;
  }
  const std::size_t full = (static_cast<std::size_t>(1) << n) - 1;
  std::vector<float> memo(full + 1, -1.0f);
  std::vector<std::int8_t> choice(full + 1, -1);   // -1 = skip, 2*i+? 编码选中的对
  std::vector<std::int8_t> choice_j(full + 1, -1);
  auto solve = [&](auto&& self, std::size_t mask) -> float {
    if (mask == 0) return 0.0f;
    if (memo[mask] >= 0.0f) return memo[mask];
    const std::size_t first = static_cast<std::size_t>(__builtin_ctzll(mask));
    const std::size_t without = mask & ~(static_cast<std::size_t>(1) << first);
    float best = self(self, without);  // 放弃 first
    int best_i = -1, best_j = -1;
    for (const auto& [right, score] : adjacency[first]) {
      if (right < 0 || static_cast<std::size_t>(right) >= n) continue;
      const std::size_t bit = static_cast<std::size_t>(1) << right;
      if (!(mask & bit)) continue;
      const float value = score + self(self, without & ~bit);
      if (value > best + 1e-6f) {
        best = value;
        best_i = static_cast<int>(first);
        best_j = right;
      }
    }
    memo[mask] = best;
    if (best_i >= 0 && best > self(self, without) + 1e-6f) {
      choice[mask] = static_cast<std::int8_t>(best_i);
      choice_j[mask] = static_cast<std::int8_t>(best_j);
    }
    return best;
  };
  solve(solve, full);
  // 回溯，记录被选中的 (left,right) 对。
  std::vector<std::pair<int, int>> selected;
  std::size_t mask = full;
  while (mask != 0) {
    const std::size_t first = static_cast<std::size_t>(__builtin_ctzll(mask));
    const std::size_t without = mask & ~(static_cast<std::size_t>(1) << first);
    if (choice[mask] == static_cast<std::int8_t>(first) && choice_j[mask] >= 0) {
      const int right = choice_j[mask];
      selected.push_back({static_cast<int>(first), right});
      mask = without & ~(static_cast<std::size_t>(1) << right);
    } else {
      mask = without;
    }
  }
  std::sort(selected.begin(), selected.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<Armor> armors;
  for (const auto& [left, right] : selected) {
    for (const auto& candidate : candidates) {
      if (candidate.left == static_cast<std::size_t>(left) &&
          candidate.right == static_cast<std::size_t>(right)) {
        armors.push_back(candidate.armor);
        break;
      }
    }
  }
  return armors;
}

std::vector<Armor> pair_light_masks(const std::array<cv::Mat, 2>& masks,
                                    const std::array<cv::Mat, 2>& differences,
                                    bool allow_thin_bars = false) {
  std::vector<LightBar> lights;
  for (int color = 0; color < 2; ++color) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(masks[color], contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& contour : contours) {
      const cv::RotatedRect rect = cv::minAreaRect(contour);
      float length = std::max(rect.size.width, rect.size.height);
      float width = std::min(rect.size.width, rect.size.height);
      // 严格路径（3–4.5 m）保持与基线完全一致：面积只允许用真实轮廓面积，避免细长
      // 噪点/背景条纹通过面积门限变成伪灯条。
      float area = static_cast<float>(cv::contourArea(contour));
      // 远距离兜底路径：6 m 灯条在图像上只有 1 px 宽，minAreaRect 退化为零宽、
      // contourArea≈0，必须用 bbox 短边兜底并允许 长*宽 作为面积度量。
      if (allow_thin_bars) {
        if (width < 1.0f) {
          const cv::Rect box = cv::boundingRect(contour);
          width = std::max(1.0f, static_cast<float>(std::min(box.width, box.height)));
          length = std::max(length, static_cast<float>(std::max(box.width, box.height)));
        }
        area = std::max(area, length * width);
      }
      // 灯条必须是"细条"：真实 LED 灯条在 3–6 m 上宽 2–5 px、长 12–60 px，长宽比
      // 中位数 8（实测 284 个候选 p25=4、p50=8）。把下限从 2.0 提到 2.6 可以剔掉
      // "贴边板两条灯条连成一块"的合并块（10–20 px 宽、长宽比 ~1.6–2.5）——这种块
      // 会被当成灯条与相邻板配对，把相邻板的正确配对也吃掉，导致旋转靶在 ~55° 以上
      // 整段（200–300 ms）无检测。
      // 粘连灯条再分割（默认关）：板转到 >55° 时同一块贴边板的两条灯条会被辉光
      // 粘成一块 10–20 px 宽、长宽比 1.6–2.5 的块，旧逻辑直接丢弃 → 200–300 ms
      // 无检测。这里在块内用**更高阈值**再二值化（LED 核心比中间的辉光桥亮），
      // 子轮廓重新走一遍单灯条门限；任一子灯条不合格就整块丢弃（与旧行为一致）。
      if (length / width < 2.6f && split_merged_bars_enabled() && width >= 4.0f &&
          area >= 40.0f) {
        // A 方案 v2：横向 1D 剖面的双峰/谷分割。置信度不足时回退旧的高阈值
        // 再二值化（v1），两者都失败则整块丢弃（与关闭时行为一致）。
        if (split_merged_v2_enabled()) {
          cv::Point2f dir(0.0f, 1.0f);
          {
            cv::Point2f corners[4];
            const cv::RotatedRect axis_rect = cv::minAreaRect(contour);
            axis_rect.points(corners);
            const cv::Point2f e1 = corners[1] - corners[0];
            const cv::Point2f e2 = corners[2] - corners[1];
            dir = cv::norm(e1) > cv::norm(e2) ? e1 : e2;
            dir *= 1.0f / std::max(1e-6f, static_cast<float>(cv::norm(dir)));
            if (dir.y < 0.0f) dir *= -1.0f;
          }
          SplitMergedOptions split_options;
          const SplitMergedResult split = split_merged_lightbar(
              differences[color], rect.center, dir, std::max(length, 6.0f), width,
              split_options);
          if (split.ok) {
            for (int bar = 0; bar < 2; ++bar) {
              lights.push_back({split.center[bar], split.top[bar], split.bottom[bar],
                                split.length[bar], dir, color});
            }
            continue;
          }
        }
        const cv::Rect box = cv::boundingRect(contour);
        const int margin = 2;
        const cv::Rect roi = (box + cv::Point(-margin, -margin) +
                              cv::Size(2 * margin, 2 * margin)) &
                             cv::Rect(0, 0, differences[color].cols, differences[color].rows);
        if (roi.width >= 4 && roi.height >= 6) {
          cv::Mat patch, high;
          cv::threshold(differences[color](roi), high, 130.0, 255.0, cv::THRESH_BINARY);
          patch = high;
          std::vector<std::vector<cv::Point>> sub_contours;
          cv::findContours(patch, sub_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
          for (const auto& sub : sub_contours) {
            const cv::RotatedRect sub_rect = cv::minAreaRect(sub);
            float sub_length = std::max(sub_rect.size.width, sub_rect.size.height);
            float sub_width = std::min(sub_rect.size.width, sub_rect.size.height);
            const float sub_area = static_cast<float>(cv::contourArea(sub));
            if (sub_area < 8.0f || sub_length < 6.0f || sub_width < 1.0f ||
                sub_length / sub_width < 2.6f || sub_length / sub_width > 35.0f)
              continue;
            cv::Point2f corners[4];
            sub_rect.points(corners);
            const cv::Point2f e1 = corners[1] - corners[0];
            const cv::Point2f e2 = corners[2] - corners[1];
            cv::Point2f sub_direction = cv::norm(e1) > cv::norm(e2) ? e1 : e2;
            sub_direction *= 1.0f / static_cast<float>(cv::norm(sub_direction));
            if (sub_direction.y < 0.0f) sub_direction *= -1.0f;
            if (sub_direction.y < 0.866f) continue;
            const cv::Point2f sub_top = sub_rect.center - sub_direction * (sub_length * 0.5f);
            const cv::Point2f sub_bottom = sub_rect.center + sub_direction * (sub_length * 0.5f);
            lights.push_back({sub_rect.center, sub_top, sub_bottom, sub_length, sub_direction,
                              color});
          }
        }
        continue;
      }
      if (area < 8.0f || length < 6.0f || width < 1.0f || length / width < 2.6f ||
          length / width > 35.0f)
        continue;

      cv::Point2f corners[4];
      rect.points(corners);
      const cv::Point2f edge1 = corners[1] - corners[0];
      const cv::Point2f edge2 = corners[2] - corners[1];
      cv::Point2f direction = cv::norm(edge1) > cv::norm(edge2) ? edge1 : edge2;
      direction *= 1.0f / static_cast<float>(cv::norm(direction));
      if (direction.y < 0.0f) direction *= -1.0f;
      if (direction.y < 0.866f) continue;
      cv::Point2f top = rect.center - direction * (length * 0.5f);
      cv::Point2f bottom = rect.center + direction * (length * 0.5f);
      // 端点亚像素精修（默认关闭，detection.lightbar_subpixel / RM_LIGHTBAR_SUBPIXEL
      // 打开）：minAreaRect 的端点受二值化呼吸影响，沿长轴逐帧抖 ~1.9 px；这里用
      // 差分图 1D 剖面的 50% 交点重新定位。失败时精修原样返回上面的端点，
      // 因此关闭或回退时检测输出与旧路径逐位一致。
      const LightBarRefineOptions& refine = lightbar_refine_options();
      if (refine.enabled) {
        const LightBarRefineResult refined = refine_lightbar_endpoints(
            differences[color], rect.center, direction, length, width, refine);
        if (refined.refined()) {
          top = refined.top;
          bottom = refined.bottom;
          length = refined.length;
        }
      }
      lights.push_back({rect.center, top, bottom, length, direction, color});
    }
  }

  std::sort(lights.begin(), lights.end(), [](const LightBar& a, const LightBar& b) {
    return a.center.x < b.center.x;
  });
  std::vector<ArmorCandidate> candidates;
  for (std::size_t i = 0; i < lights.size(); ++i) {
    for (std::size_t j = i + 1; j < lights.size(); ++j) {
      const auto& left = lights[i];
      const auto& right = lights[j];
      if (left.color != right.color) continue;
      const float average_length = (left.length + right.length) * 0.5f;
      const float length_ratio = std::min(left.length, right.length) / std::max(left.length, right.length);
      const float horizontal = (right.center.x - left.center.x) / average_length;
      const float vertical = std::abs(right.center.y - left.center.y) / average_length;
      const float alignment = left.direction.dot(right.direction);
      // horizontal 下限保持 1.2：实测放宽到 0.9 会把场地围栏/立柱的竖直灯带
      // 配成近距离伪装甲（PnP 距离 ~1.4m），跟踪器锁死后全场景 0 命中。
      // 旋转靶板转到 ~60° 偏航时会因此丢检，交给跟踪层的换板重捕处理。
      if (length_ratio < 0.5f || horizontal < 1.2f || horizontal > 4.5f ||
          vertical > 0.5f || alignment < 0.906f)
        continue;

      Armor armor;
      armor.corners = {left.top, right.top, right.bottom, left.bottom};
      armor.large_armor = horizontal > 3.2f;
      // 当前教学/考核靶（STATIC_3 / TRANSLATING_4 / ROTATING_2）全部为小板装甲。
      // 旋转靶上可见的两块板呈 V 形排列，旋转到过渡角度时容易把"左板右灯条 +
      // 右板左灯条"配成大板（horizontal≈3.5），投影框跨越两板之间，属于伪观测：
      // PnP 会解出错误位姿并导致弹着车身。这里按配置策略拒绝大板候选，
      // 让剩余灯条重新参与正常配对；关闭策略时行为与原来完全一致。
      // 跨板伪配对：bar_horizontal 双峰实测 —— 真实小板 2.35–2.8，跨板伪配对
      // 3.2–3.8（1332 帧 / 1346 个检测的分位数）。阈值放在两峰之间，只去掉伪配对。
      //
      // 但比例是两个量化量的商：灯条只有 1 px 宽时长度被阈值削短，比值会被抬高。
      // 6 m 远静止靶实测灯条 11–13 px、bar_h 被抬到 3.0–3.6，硬阈值 3.0 会把真实
      // 小板也拒掉（远静止空检率 0.8%→29.5%，开火率 98.5%→43.8%）。所以只在
      // "灯条长度 ≥ 14 px（≈4.9 m 以内）"时才相信这个比例——旋转靶在 4.5 m
      // （长度 ~16 px）仍然受这条门限保护，6 m 远静止靶回到旧行为。
      static const double min_ratio_length_px = 14.0;
      if (detection_options.max_bar_ratio > 0 && average_length >= min_ratio_length_px &&
          horizontal > detection_options.max_bar_ratio)
        continue;
      // 大板（训练/考核场景不存在）：比例可信时按比例拒绝；灯条过短（6 m）时
      // 比例被削短效应抬高，只能用 large_armor 的旧判据兜住伪配对。
      // max_bar_ratio<=0 时整段检测策略一起回退到旧行为（A/B 用）。
      if (detection_options.max_bar_ratio > 0 && armor.large_armor) continue;
      // 大板候选（horizontal>3.2）在训练/考核场景不存在：实测保留它（而不是让
      // 跟踪器用大板模型拟合伪配对）对 6 m 远静止靶更稳（两次 72.6/82.1%，去掉后
      // 47.8–72.6%），因此保留。
      armor.class_id = -1;
      armor.bar_horizontal = horizontal;
      armor.bar_vertical = vertical;
      armor.bar_alignment = alignment;
      // 几何匹配评分，不是数字分类或神经网络的概率。
      armor.confidence = std::clamp(static_cast<double>(length_ratio * alignment * (1.0f - vertical)), 0.0, 1.0);
      candidates.push_back({armor, i, j});
    }
  }

  // 贪心配对顺序：真实同板的两条灯条间距总是最小，因此优先配"横向比例更小"的
  // 候选；比例相同再按原有几何置信度排序（保持与旧行为的可解释性）。
  std::sort(candidates.begin(), candidates.end(), [](const ArmorCandidate& a, const ArmorCandidate& b) {
    if (detection_options.prefer_adjacent) {
      const float ratio_a = a.armor.bar_horizontal;
      const float ratio_b = b.armor.bar_horizontal;
      if (std::abs(ratio_a - ratio_b) > 1e-3f) return ratio_a < ratio_b;
    }
    return a.armor.confidence > b.armor.confidence;
  });
  if (global_pairing_enabled()) return select_pairs_global(lights, candidates);
  std::vector<bool> used(lights.size(), false);
  std::vector<Armor> armors;
  for (const auto& candidate : candidates) {
    if (used[candidate.left] || used[candidate.right]) continue;
    used[candidate.left] = used[candidate.right] = true;
    armors.push_back(candidate.armor);
  }
  return armors;
}

// ---- B-fast v2：低延迟局部阈值检测（只在严格路径为空时调用）----
std::vector<Armor> detect_local_fast(const std::array<cv::Mat, 2>& differences,
                                     float* roi_fraction, bool allow_memory = true) {
  cv::Rect roi;
  if (allow_memory) {
    roi = fast_local_roi(differences[0].size(), roi_fraction);
  } else {
    roi = cv::Rect(0, 0, differences[0].cols, differences[0].rows);
    *roi_fraction = 1.0f;
  }
  const bool full_image = roi.x == 0 && roi.y == 0 && roi.width == differences[0].cols &&
                          roi.height == differences[0].rows;
  std::array<cv::Mat, 2> local_masks;
  for (int color = 0; color < 2; ++color) {
    const cv::Mat crop = differences[color](roi);
    cv::Mat small;
    bool downsampled = false;
    if (crop.cols >= 160 && crop.rows >= 120) {
      cv::resize(crop, small, cv::Size(), 0.5, 0.5, cv::INTER_AREA);
      downsampled = true;
    } else {
      small = crop;
    }
    cv::Mat background;
    cv::blur(small, background, cv::Size(11, 11));  // 等效全分辨率 ~22px 均值背景
    cv::Mat contrast;
    cv::subtract(small, background, contrast, cv::noArray(), CV_16S);
    cv::Mat positive;
    contrast.convertTo(positive, CV_8U);  // 负值/溢出饱和
    cv::Mat local_small;
    cv::threshold(positive, local_small, fast_local_value(), 255, cv::THRESH_BINARY);
    if (downsampled) {
      cv::resize(local_small, local_masks[color], crop.size(), 0.0, 0.0, cv::INTER_NEAREST);
    } else {
      local_masks[color] = local_small;
    }
    if (fast_local_floor() > 0.0) {
      cv::Mat absolute;
      cv::threshold(crop, absolute, fast_local_floor(), 255, cv::THRESH_BINARY);
      cv::bitwise_and(local_masks[color], absolute, local_masks[color]);
    }
  }
  std::array<cv::Mat, 2> roi_differences{differences[0](roi), differences[1](roi)};
  auto armors = pair_light_masks(local_masks, roi_differences, true);
  std::vector<Armor> filtered;
  filtered.reserve(armors.size());
  for (auto& armor : armors) {
    bool inside = true;
    for (auto& corner : armor.corners) {
      corner += cv::Point2f(static_cast<float>(roi.x), static_cast<float>(roi.y));
      if (corner.x < static_cast<float>(roi.x + 1) ||
          corner.x > static_cast<float>(roi.x + roi.width - 2) ||
          corner.y < static_cast<float>(roi.y + 1) ||
          corner.y > static_cast<float>(roi.y + roi.height - 2))
        inside = false;
    }
    if (inside) filtered.push_back(armor);
  }
  (void)full_image;
  return filtered;
}

std::vector<Armor> detect_opencv(const cv::Mat& image) {
  if (image.empty() || image.type() != CV_8UC3) return {};
  ++detection_call_counter();

  std::vector<cv::Mat> channels;
  cv::split(image, channels);
  // 差分图与阈值无关：算一次，严格路径/低阈值兜底路径共用（原实现每条路径各算一遍）。
  std::array<cv::Mat, 2> differences;
  std::array<cv::Mat, 2> masks;
  // 严格路径阈值。旋转靶在 ~45° 相位时一块板的"外圈"灯条只有 15 px 长、亮度过
  // 不了 70，配对只剩跨板两条内侧灯条（比例 3.5，是伪配对），于是整帧丢检。
  // 阈值可配（RM_LIGHTBAR_THRESHOLD），离线扫描 40/50/60/70 后按"漏检帧数 +
  // 伪配对比例"选默认值。
  static const double strict_threshold = [] {
    const char* value = std::getenv("RM_LIGHTBAR_THRESHOLD");
    const double threshold = value ? std::atof(value) : 70.0;
    return std::isfinite(threshold) && threshold >= 10.0 && threshold <= 200.0 ? threshold : 70.0;
  }();
  for (int color = 0; color < 2; ++color) {
    cv::subtract(channels[color == 0 ? 2 : 0], channels[color == 0 ? 0 : 2], differences[color]);
    cv::threshold(differences[color], masks[color], strict_threshold, 255, cv::THRESH_BINARY);
  }
  static int consecutive_empty = 0;
  auto armors = pair_light_masks(masks, differences);
  if (!armors.empty()) {
    consecutive_empty = 0;
    remember_detections(armors);
    detection_trace().write("strict", armors.size(), 0, 0.0f);
    return armors;
  }
  // 低阈值兜底（默认开启，RM_FAR_RECOVERY=0 可关）：仿真相机 fx=1303.7，6 m 时灯条只有
  // 约 9-13 px 高、1 px 宽，抗锯齿后 B-R 峰值约 80-90，70 阈值只剩 1 px 宽、面积趋近 0，
  // 严格门限必然丢检。旋转靶在 ~45° 相位时一块板的外圈灯条同样过不了 70，配对只剩
  // 跨板两条内侧灯条（比例 3.5 = 伪配对），整帧丢检：实测 734 帧里 254 帧（35%）空。
  //
  // 兜底帧数的 A/B（旋转场景 734 帧，离线条带检测）：
  //   连续 12 帧才兜底：空 254 帧（35%），0.73 检测/帧
  //   连续  3 帧兜底：  空 137 帧（19%），1.19 检测/帧
  //   当帧兜底（=1）：   空  34 帧（ 5%），1.16 检测/帧；bar_h p99=2.99，没有伪配对
  // 因此默认改为"严格路径当帧为空就立刻低阈值兜底"；跨板伪配对由配对比例门限
  // （3.0）挡住，不再需要靠延迟兜底来回避。
  // B-fast v2：两级触发——严格路径为空才跑；优先在"上一帧接受检测框"的 ROI 内做
  // 低延迟局部阈值（0.5x 降采样 + box 背景），弱候选被 ROI 结构性限制在预测板附近。
  if (fast_local_threshold_enabled()) {
    // 第一级：上一帧检测框 ROI 内（跟住目标，弱候选被 ROI 门控）。
    float roi_fraction = 1.0f;
    auto fast_armors = detect_local_fast(differences, &roi_fraction);
    if (!fast_armors.empty()) {
      consecutive_empty = 0;
      remember_detections(fast_armors);
      detection_trace().write("local_fast_roi", 0, fast_armors.size(), roi_fraction);
      return fast_armors;
    }
    // 第二级：ROI 内没找到才回退整帧局部阈值。只发生在"本来就没有控制输出"的
    // 丢检帧，结构上不增加有控制帧的延迟；用于首帧/换板/ROI 跟不上时重新捕获。
    if (roi_fraction < 0.999f) {
      auto full_armors = detect_local_fast(differences, &roi_fraction, false);
      if (!full_armors.empty()) {
        consecutive_empty = 0;
        remember_detections(full_armors);
        detection_trace().write("local_fast_full", 0, full_armors.size(), 1.0f);
        return full_armors;
      }
      detection_trace().write("local_fast_miss", 0, 0, 1.0f);
    }
  }

  // B 方案：局部对比度自适应阈值（默认关闭）。远距（6 m）灯条只有 1 px 宽、
  // 差分峰值 80–90，固定 70 阈值会把宽度削成 0；这里先用 21x21 中值背景做
  // 局部对比度归一化，在"比邻域背景亮 N DN 且绝对差分不低于 floor"的像素上
  // 二值化，再用允许细条的门限配对。局部归一化同时抑制大面积渐晕/场地灯。
  if (local_threshold_enabled()) {
    std::array<cv::Mat, 2> local_masks;
    for (int color = 0; color < 2; ++color) {
      cv::Mat background;
      cv::medianBlur(differences[color], background, 21);
      cv::Mat contrast;
      cv::subtract(differences[color], background, contrast, cv::noArray(), CV_16S);
      cv::Mat positive;
      contrast.convertTo(positive, CV_8U);  // 负值/溢出饱和到 0/255
      cv::threshold(positive, local_masks[color], local_threshold_value(), 255,
                    cv::THRESH_BINARY);
      if (local_threshold_floor() > 0.0) {
        cv::Mat absolute;
        cv::threshold(differences[color], absolute, local_threshold_floor(), 255,
                      cv::THRESH_BINARY);
        cv::bitwise_and(local_masks[color], absolute, local_masks[color]);
      }
    }
    armors = pair_light_masks(local_masks, differences, true);
    if (!armors.empty()) {
      consecutive_empty = 0;
      remember_detections(armors);
      detection_trace().write("local_slow", 0, armors.size(), 1.0f);
      return armors;
    }
  }
  static const bool far_recovery = [] {
    const char* value = std::getenv("RM_FAR_RECOVERY");
    return value == nullptr || std::string(value) != "0";
  }();
  if (!far_recovery) {
    detection_trace().write("empty", 0, 0, 0.0f);
    return {};
  }
  static const int recovery_frames = [] {
    const char* value = std::getenv("RM_FAR_RECOVERY_FRAMES");
    const int frames = value ? std::atoi(value) : 12;
    return frames >= 1 && frames <= 100 ? frames : 12;
  }();
  if (++consecutive_empty < recovery_frames) {
    detection_trace().write("hold", 0, 0, 0.0f);
    return {};
  }
  for (int color = 0; color < 2; ++color)
    cv::threshold(differences[color], masks[color], 40, 255, cv::THRESH_BINARY);
  auto recovered = pair_light_masks(masks, differences, true);
  remember_detections(recovered);
  detection_trace().write("far", 0, recovered.size(), 1.0f);
  return recovered;
}

std::vector<Armor> detect_pose(const cv::Mat& image) {
  constexpr int input_size = 640;
  static const float score_threshold = [] {
    const char* value = std::getenv("RM_POSE_CONF");
    const float threshold = value ? std::stof(value) : 0.25f;
    if (!std::isfinite(threshold) || threshold <= 0.0f || threshold >= 1.0f)
      throw std::runtime_error("RM_POSE_CONF 必须在 0 和 1 之间");
    return threshold;
  }();
  if (image.empty() || image.type() != CV_8UC3) return {};

  const double scale = std::min(static_cast<double>(input_size) / image.cols,
                                static_cast<double>(input_size) / image.rows);
  const int width = cvRound(image.cols * scale);
  const int height = cvRound(image.rows * scale);
  const int pad_x = (input_size - width) / 2;
  const int pad_y = (input_size - height) / 2;
  cv::Mat resized, padded(input_size, input_size, CV_8UC3, cv::Scalar(114, 114, 114));
  cv::resize(image, resized, {width, height});
  resized.copyTo(padded(cv::Rect(pad_x, pad_y, width, height)));
  const auto outputs = pose_forward(cv::dnn::blobFromImage(padded, 1.0 / 255.0, {}, {}, true, false));

  std::vector<Armor> candidates;
  std::vector<cv::Rect> boxes;
  std::vector<float> scores;
  for (const auto& output : outputs) {
    if (output.dims != 4 || output.size[0] != 1 || output.size[1] != 26 ||
        output.size[2] != output.size[3])
      throw std::runtime_error("ONNX 输出格式错误；请使用配套 export_pose.py 导出的 640 模型");
    const int side = output.size[2];
    const float stride = static_cast<float>(input_size) / side;
    for (int y = 0; y < side; ++y) {
      for (int x = 0; x < side; ++x) {
        const int offset = y * side + x;
        int class_id = 0;
        float confidence = 0.0f;
        for (int c = 0; c < 14; ++c) {
          const float probability = output.ptr<float>(0, 4 + c)[offset];
          if (probability > confidence) { confidence = probability; class_id = c; }
        }
        if (confidence < score_threshold) continue;
        auto value = [&](int channel) { return output.ptr<float>(0, channel)[offset]; };
        const float x1 = ((x + 0.5f - value(0)) * stride - pad_x) / scale;
        const float y1 = ((y + 0.5f - value(1)) * stride - pad_y) / scale;
        const float x2 = ((x + 0.5f + value(2)) * stride - pad_x) / scale;
        const float y2 = ((y + 0.5f + value(3)) * stride - pad_y) / scale;
        if (!std::isfinite(x1 + y1 + x2 + y2) || x2 <= x1 || y2 <= y1) continue;
        Armor armor;
        armor.class_id = class_id;
        armor.confidence = confidence;
        // 数据标签为左上、左下、右下、右上，转换为培训接口的顺序。
        constexpr int point_order[4] = {0, 3, 2, 1};
        bool valid = true;
        for (int k = 0; k < 4; ++k) {
          const int point = point_order[k];
          const float px = ((value(18 + point * 2) + x + 0.5f) * stride - pad_x) / scale;
          const float py = ((value(19 + point * 2) + y + 0.5f) * stride - pad_y) / scale;
          valid = valid && std::isfinite(px) && std::isfinite(py);
          armor.corners[k] = {px, py};
        }
        if (!valid) continue;
        const double plate_width = (cv::norm(armor.corners[1] - armor.corners[0]) +
                                    cv::norm(armor.corners[2] - armor.corners[3])) * 0.5;
        const double plate_height = (cv::norm(armor.corners[3] - armor.corners[0]) +
                                     cv::norm(armor.corners[2] - armor.corners[1])) * 0.5;
        const std::vector<cv::Point2f> polygon(armor.corners.begin(), armor.corners.end());
        if (plate_height < 2.0 || plate_width / plate_height < 1.2 ||
            plate_width / plate_height > 6.0 || !cv::isContourConvex(polygon) ||
            cv::contourArea(polygon) < 4.0)
          continue;
        armor.large_armor = plate_height > 0.0 && plate_width / plate_height > 3.2;
        candidates.push_back(armor);
        boxes.emplace_back(cv::Point(cvRound(x1), cvRound(y1)), cv::Point(cvRound(x2), cvRound(y2)));
        scores.push_back(confidence);
      }
    }
  }
  std::vector<Armor> armors;
  for (int class_id = 0; class_id < 14; ++class_id) {
    std::vector<cv::Rect> class_boxes;
    std::vector<float> class_scores;
    std::vector<std::size_t> indices;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      if (candidates[i].class_id != class_id) continue;
      class_boxes.push_back(boxes[i]); class_scores.push_back(scores[i]); indices.push_back(i);
    }
    std::vector<int> keep;
    cv::dnn::NMSBoxes(class_boxes, class_scores, score_threshold, 0.45f, keep);
    for (int index : keep) armors.push_back(candidates[indices[index]]);
  }
  return armors;
}


// hybrid 异步分类的运行时配置（W4）：env 优先，其次 configs/simulation.yaml 的
// detection.hybrid_async；其余阈值/预算沿用旧 RM_HYBRID_* env 语义（默认值不变）。
bool hybrid_async_enabled() {
  // 只解析一次（YAML::LoadFile 不能每帧做）；env 优先于 YAML。
  static const bool enabled = [] {
    if (const char* value = std::getenv("RM_HYBRID_ASYNC")) return parse_switch(value);
    const std::string path = runtime_config_path();
    if (!path.empty()) {
      try {
        const YAML::Node root = YAML::LoadFile(path);
        const YAML::Node detection = root["detection"];
        if (detection && detection["hybrid_async"])
          return detection["hybrid_async"].as<bool>();
      } catch (const std::exception&) {
        // 缺 detection 段/文件不可读只是"用默认值"；不能因此让检测启动失败。
      }
    }
    return true;
  }();
  return enabled;
}

HybridOptions resolve_hybrid_options() {
  HybridOptions options;
  // 网络后端（RM_POSE_SOCKET / RM_POSE_MODEL）完全未配置时保留旧的同步路径：
  // 旧行为是首帧立即抛错（fail-closed），异步化不应把启动配置错误静默吞掉。
  // 运行中 socket 断连/服务端超时走 worker 的优雅降级（保留几何、class=-1）。
  options.async = hybrid_async_enabled() && pose_backend_configured();
  if (const char* reuse = std::getenv("RM_HYBRID_REUSE_CACHE")) {
    options.reuse_classification = parse_switch(reuse);
  }
  if (const char* budget = std::getenv("RM_HYBRID_INFERENCE_BUDGET")) {
    const int parsed = std::atoi(budget);
    if (parsed >= 1 && parsed <= 16) options.inference_budget = parsed;
  }
  if (const char* value = std::getenv("RM_HYBRID_MIN_CONF")) {
    const double parsed = std::stod(value);
    if (std::isfinite(parsed) && parsed > 0 && parsed <= 1) options.min_confidence = parsed;
  }
  if (const char* value = std::getenv("RM_HYBRID_MIN_MARGIN")) {
    const double parsed = std::stod(value);
    if (std::isfinite(parsed) && parsed >= 0 && parsed <= 1) options.min_margin = parsed;
  }
  options.prepare_crop = hybrid_prepare_crop;
  options.lightbars = [](const cv::Mat& image) { return detect_opencv(image); };
  options.pose = [](const cv::Mat& image) { return detect_pose(image); };
  return options;
}

}  // namespace

void set_rotation_split_hint(bool enabled) { g_rotation_split_hint = enabled; }

void set_global_pairing_hint(bool enabled) { g_global_pairing_hint = enabled; }

std::vector<Armor> lesson03_lightbars(const cv::Mat& image) {
  return detect_opencv(image);
}

std::vector<Armor> lesson03_detection_roi(const cv::Mat& image, const cv::Rect& roi,
                                          double threshold) {
  if (image.empty() || image.type() != CV_8UC3) return {};
  cv::Rect window = roi & cv::Rect(0, 0, image.cols, image.rows);
  if (window.width < 16 || window.height < 8) return {};
  const cv::Mat crop = image(window);
  std::vector<cv::Mat> channels;
  cv::split(crop, channels);
  std::array<cv::Mat, 2> differences;
  std::array<cv::Mat, 2> masks;
  const double level = std::isfinite(threshold) && threshold >= 10.0 && threshold <= 200.0
                           ? threshold : 40.0;
  for (int color = 0; color < 2; ++color) {
    cv::subtract(channels[color == 0 ? 2 : 0], channels[color == 0 ? 0 : 2], differences[color]);
    cv::threshold(differences[color], masks[color], level, 255, cv::THRESH_BINARY);
  }
  auto armors = pair_light_masks(masks, differences, true);
  for (auto& armor : armors)
    for (auto& corner : armor.corners) corner += cv::Point2f(static_cast<float>(window.x),
                                                             static_cast<float>(window.y));
  return armors;
}

void configure_detection(const DetectionOptions& options) {
  detection_options = options;
  // 环境变量便于 A/B 与现场快速回退（不改变 YAML 口径时可覆盖）。
  if (const char* ratio = std::getenv("RM_ARMOR_RATIO_MAX")) {
    const double value = std::atof(ratio);
    if (std::isfinite(value)) detection_options.max_bar_ratio = value;
  }
  if (const char* policy = std::getenv("RM_ARMOR_SIZE_POLICY")) {
    // both = 退回旧行为（接受大板/跨板伪配对候选）。
    detection_options.prefer_adjacent = std::string(policy) != "both";
    if (std::string(policy) == "both") detection_options.max_bar_ratio = 0.0;
  }
}

std::vector<Armor> lesson03_detection(const cv::Mat& image) {
  if (image.empty() || image.type() != CV_8UC3) return {};
  const char* selected = std::getenv("RM_DETECTOR");
  const std::string mode = selected ? selected : "opencv";
  if (mode == "opencv") return detect_opencv(image);
  if (mode == "pose") return detect_pose(image);
  if (mode == "hybrid") return hybrid_detection(image, resolve_hybrid_options());
  throw std::runtime_error("RM_DETECTOR 只能设为 opencv、pose 或 hybrid");
}
}  // namespace training
