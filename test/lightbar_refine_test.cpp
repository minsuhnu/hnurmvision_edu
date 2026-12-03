// 灯条端点亚像素精修的合成图像测试。
//
// 合成：1440x1080 之外的 256x256 小图（同相机尺度），在 B 通道渲染一条抗锯齿的
// 竖直细条（可选高斯模糊、背景渐变、高斯噪声），R 通道只有背景；差分图 = B - R，
// 与 lesson03 检测层完全一致。真值 = 渲染时的几何端点。
//
// 对比：
//   1) 基线：差分图按 70 二值化 -> findContours -> minAreaRect -> 长轴端点
//      （这就是当前 lesson03_detection 的端点，也是 1.88 px 竖直抖动的来源）
//   2) 精修：refine_lightbar_endpoints() 在 minAreaRect 中心/方向/长度附近做
//      0.25 px 步长的 1D 剖面 50% 交点。
//
// 打印各 长度 x 宽度 组合的 p50/p90 误差，并断言：
//   * 每个组合 p50 <= 0.30 px，且比基线至少好 30%；
//   * 1 px 宽 / 12 px 长的极端细条不崩：失败时必须原样回退（fail-safe）；
//   * 总开关关闭时返回值与输入几何完全一致。
#include "lightbar_refine.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace training;

namespace {
constexpr double kPi = 3.14159265358979323846;

void check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

struct RenderOptions {
  float amplitude = 190.0f;   // 灯条相对背景的 B-R 峰值
  float background = 28.0f;   // 蓝通道背景
  float gradient = 8.0f;      // B-R 背景沿 x 的渐变幅度（DN）
  float blur_sigma = 0.8f;    // 渲染/镜头模糊（LED 光晕）
  float noise_sigma = 1.6f;   // 传感器噪声（B、R 独立）
  // 逐帧亮度呼吸：仿真相机对 LED 的曝光/渲染采样抖动。整体亮度随帧变化时，
  // 固定阈值（70）的二值化边界会跟着动，而 50% 剖面对整体缩放不敏感——这正是
  // 精修要解决的机制。
  float brightness_jitter = 0.25f;
};

// 有符号距离（旋转矩形内部为负），用于 1 px 抗锯齿覆盖率。
double rectangle_distance(double along, double across, double half_length, double half_width) {
  const double qx = std::abs(along) - half_length;
  const double qy = std::abs(across) - half_width;
  const double outside = std::hypot(std::max(qx, 0.0), std::max(qy, 0.0));
  return outside + std::min(std::max(qx, qy), 0.0);
}

struct Bar {
  cv::Point2f center;
  cv::Point2f axis;   // 单位向量，指向"下"（y > 0）
  float length = 0.0f;
  float width = 0.0f;
  cv::Point2f top() const { return center - axis * (length * 0.5f); }
  cv::Point2f bottom() const { return center + axis * (length * 0.5f); }
};

cv::Mat render_frame(int rows, int cols, const Bar& bar, const RenderOptions& options,
                     float amplitude_scale, std::mt19937& rng) {
  cv::Mat blue(rows, cols, CV_32F), red(rows, cols, CV_32F);
  const double half_length = 0.5 * bar.length;
  const double half_width = 0.5 * bar.width;
  const cv::Point2f normal(-bar.axis.y, bar.axis.x);
  for (int y = 0; y < rows; ++y) {
    float* b = blue.ptr<float>(y);
    float* r = red.ptr<float>(y);
    for (int x = 0; x < cols; ++x) {
      const double dx = x - bar.center.x;
      const double dy = y - bar.center.y;
      const double along = dx * bar.axis.x + dy * bar.axis.y;
      const double across = dx * normal.x + dy * normal.y;
      const double distance = rectangle_distance(along, across, half_length, half_width);
      // coverage 在几何边界处正好 = 0.5，因此"50% 交点"就是真值端点（模糊是对称的）。
      const double coverage = std::clamp(0.5 - distance, 0.0, 1.0);
      const double gradient = options.gradient * static_cast<double>(x) / (cols - 1);
      b[x] = options.background + gradient +
             static_cast<float>(options.amplitude * amplitude_scale * coverage);
      r[x] = options.background;
    }
  }
  if (options.blur_sigma > 0.0f) {
    const int kernel = std::max(3, 2 * static_cast<int>(std::ceil(2.0f * options.blur_sigma)) + 1);
    cv::GaussianBlur(blue, blue, cv::Size(kernel, kernel), options.blur_sigma);
    cv::GaussianBlur(red, red, cv::Size(kernel, kernel), options.blur_sigma);
  }
  cv::Mat frame(rows, cols, CV_8UC3);
  std::normal_distribution<double> noise(0.0, options.noise_sigma);
  for (int y = 0; y < rows; ++y) {
    cv::Vec3b* pixel = frame.ptr<cv::Vec3b>(y);
    for (int x = 0; x < cols; ++x) {
      const double b = blue.ptr<float>(y)[x] + noise(rng);
      const double r = red.ptr<float>(y)[x] + noise(rng);
      pixel[x][0] = cv::saturate_cast<uchar>(b);  // B
      pixel[x][1] = cv::saturate_cast<uchar>(r);
      pixel[x][2] = cv::saturate_cast<uchar>(r);  // R
    }
  }
  return frame;
}

// 与 lesson03 一致：B - R 饱和减法（差分图本身与阈值无关）。
cv::Mat difference_image(const cv::Mat& frame) {
  std::vector<cv::Mat> channels;
  cv::split(frame, channels);
  cv::Mat difference;
  cv::subtract(channels[0], channels[2], difference);
  return difference;
}

struct Estimate {
  cv::Point2f top{0.0f, 0.0f};
  cv::Point2f bottom{0.0f, 0.0f};
  bool valid = false;
};

// 基线：二值化 -> 最大轮廓 -> minAreaRect -> 长轴两端点（lesson03 的现有做法）。
Estimate min_area_rect_endpoints(const cv::Mat& difference, int threshold) {
  cv::Mat mask;
  cv::threshold(difference, mask, threshold, 255, cv::THRESH_BINARY);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  Estimate estimate;
  if (contours.empty()) return estimate;
  // 1 px 宽灯条的 contourArea 就是 0（退化线段），不能拿面积当有效性判据；
  // 用"最大外接框"选主轮廓（与检测层允许细条时的口径一致）。
  const auto best = std::max_element(contours.begin(), contours.end(), [](const auto& a, const auto& b) {
    return cv::boundingRect(a).area() < cv::boundingRect(b).area();
  });
  if (best->size() < 2) return estimate;
  const cv::RotatedRect rect = cv::minAreaRect(*best);
  const float length = std::max(rect.size.width, rect.size.height);
  if (length < 1.0f) return estimate;
  cv::Point2f corners[4];
  rect.points(corners);
  const cv::Point2f edge1 = corners[1] - corners[0];
  const cv::Point2f edge2 = corners[2] - corners[1];
  cv::Point2f direction = cv::norm(edge1) > cv::norm(edge2) ? edge1 : edge2;
  direction *= 1.0f / static_cast<float>(cv::norm(direction));
  if (direction.y < 0.0f) direction *= -1.0f;
  estimate.top = rect.center - direction * (length * 0.5f);
  estimate.bottom = rect.center + direction * (length * 0.5f);
  estimate.valid = true;
  return estimate;
}

// 精修：直接用 minAreaRect 的几何量（与 lesson03 接进检测层的方式一致）。
Estimate refined_endpoints(const cv::Mat& difference, int threshold,
                           const LightBarRefineOptions& options, LightBarRefineStatus* status) {
  cv::Mat mask;
  cv::threshold(difference, mask, threshold, 255, cv::THRESH_BINARY);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  Estimate estimate;
  if (contours.empty()) return estimate;
  const auto best = std::max_element(contours.begin(), contours.end(), [](const auto& a, const auto& b) {
    return cv::boundingRect(a).area() < cv::boundingRect(b).area();
  });
  if (best->size() < 2) return estimate;
  const cv::RotatedRect rect = cv::minAreaRect(*best);
  const float length = std::max(rect.size.width, rect.size.height);
  const float width = std::min(rect.size.width, rect.size.height);
  cv::Point2f corners[4];
  rect.points(corners);
  const cv::Point2f edge1 = corners[1] - corners[0];
  const cv::Point2f edge2 = corners[2] - corners[1];
  cv::Point2f direction = cv::norm(edge1) > cv::norm(edge2) ? edge1 : edge2;
  direction *= 1.0f / static_cast<float>(cv::norm(direction));
  if (direction.y < 0.0f) direction *= -1.0f;
  const auto result = refine_lightbar_endpoints(difference, rect.center, direction, length, width,
                                                options);
  if (status) *status = result.status;
  estimate.top = result.top;
  estimate.bottom = result.bottom;
  estimate.valid = true;
  return estimate;
}

double endpoint_error(const Estimate& estimate, const Bar& truth) {
  const double direct = 0.5 * (cv::norm(estimate.top - truth.top()) +
                               cv::norm(estimate.bottom - truth.bottom()));
  const double swapped = 0.5 * (cv::norm(estimate.top - truth.bottom()) +
                                cv::norm(estimate.bottom - truth.top()));
  return std::min(direct, swapped);
}

double percentile(std::vector<double> values, double quantile) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const double position = quantile * (static_cast<double>(values.size()) - 1);
  const std::size_t low = static_cast<std::size_t>(std::floor(position));
  const std::size_t high = static_cast<std::size_t>(std::ceil(position));
  const double fraction = position - static_cast<double>(low);
  return values[low] * (1.0 - fraction) + values[high] * fraction;
}

struct CellStatistics {
  int trials = 0;
  int baseline_valid = 0;
  int refined = 0;
  std::vector<double> baseline_error;
  std::vector<double> refined_error;
  std::vector<double> baseline_length_error;
  std::vector<double> refined_length_error;
  std::map<std::string, int> fallback_reasons;
};

struct TrialConfig {
  int trials = 60;
  float length = 20.0f;
  float width = 2.0f;
  float tilt_degrees = 20.0f;
  RenderOptions render{};
  int threshold = 70;
};

CellStatistics run_cell(const TrialConfig& config, std::uint32_t seed) {
  constexpr int kSize = 256;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> phase(-0.5, 0.5);
  std::uniform_real_distribution<double> tilt(-config.tilt_degrees, config.tilt_degrees);
  std::uniform_real_distribution<double> brightness(1.0 - config.render.brightness_jitter,
                                                    1.0 + config.render.brightness_jitter);
  LightBarRefineOptions refine_options;
  refine_options.enabled = true;
  CellStatistics statistics;
  for (int trial = 0; trial < config.trials; ++trial) {
    Bar truth;
    truth.center = {kSize * 0.5f + static_cast<float>(phase(rng)),
                    kSize * 0.5f + static_cast<float>(phase(rng))};
    const double angle = tilt(rng) * kPi / 180.0;
    truth.axis = {static_cast<float>(std::sin(angle)), static_cast<float>(std::cos(angle))};
    truth.length = config.length;
    truth.width = config.width;
    const cv::Mat frame = render_frame(kSize, kSize, truth, config.render,
                                       static_cast<float>(brightness(rng)), rng);
    const cv::Mat difference = difference_image(frame);
    ++statistics.trials;
    const Estimate baseline = min_area_rect_endpoints(difference, config.threshold);
    if (!baseline.valid) continue;
    LightBarRefineStatus status = LightBarRefineStatus::kDisabled;
    const Estimate refined = refined_endpoints(difference, config.threshold, refine_options, &status);
    const double baseline_error = endpoint_error(baseline, truth);
    statistics.baseline_error.push_back(baseline_error);
    statistics.baseline_length_error.push_back(
        std::abs(cv::norm(baseline.bottom - baseline.top) - truth.length));
    ++statistics.baseline_valid;
    if (status != LightBarRefineStatus::kRefined) {
      ++statistics.fallback_reasons[lightbar_refine_status_text(status)];
      continue;
    }
    statistics.refined_error.push_back(endpoint_error(refined, truth));
    statistics.refined_length_error.push_back(
        std::abs(cv::norm(refined.bottom - refined.top) - truth.length));
    ++statistics.refined;
  }
  return statistics;
}

void print_table_header() {
  std::printf("%-4s %-4s | %-19s | %-19s | %-9s %-9s %s\n", "len", "wid",
              "minAreaRect p50/p90", "refine p50/p90", "gain(p50)", "gain(p90)", "refined");
  std::printf("%s\n", std::string(96, '-').c_str());
}

void print_table_row(float length, float width, const CellStatistics& statistics) {
  const double base50 = percentile(statistics.baseline_error, 0.50);
  const double base90 = percentile(statistics.baseline_error, 0.90);
  const double ref50 = percentile(statistics.refined_error, 0.50);
  const double ref90 = percentile(statistics.refined_error, 0.90);
  std::printf("%-4.0f %-4.0f | %6.3f / %6.3f px | %6.3f / %6.3f px | %7.1f%% %7.1f%% %d/%d\n",
              length, width, base50, base90, ref50, ref90,
              100.0 * (1.0 - (base50 > 0 ? ref50 / base50 : 1.0)),
              100.0 * (1.0 - (base90 > 0 ? ref90 / base90 : 1.0)),
              statistics.refined, statistics.baseline_valid);
}
}  // namespace

int main() {
  try {
    constexpr float kLengths[] = {12.0f, 20.0f, 40.0f, 60.0f};
    constexpr float kWidths[] = {1.0f, 2.0f, 3.0f};

    std::printf("=== 合成灯条端点误差（每格 60 帧，倾角 ±20°，光晕 sigma 0.8，噪声 1.6 DN，"
                "亮度呼吸 ±25%%）===\n");
    print_table_header();
    double worst_refined_p50 = 0.0;
    double worst_baseline_p50 = 0.0;
    for (float length : kLengths) {
      for (float width : kWidths) {
        TrialConfig config;
        config.length = length;
        config.width = width;
        // 1 px 宽的远距离细条在检测层走低阈值兜底路径（threshold 40），2–3 px 走严格路径（70）。
        config.threshold = width < 1.5f ? 40 : 70;
        const CellStatistics statistics =
            run_cell(config, static_cast<std::uint32_t>(1000 + 10 * length + width));
        print_table_row(length, width, statistics);
        if (statistics.baseline_valid >= 30) {
          const double base50 = percentile(statistics.baseline_error, 0.50);
          const double base90 = percentile(statistics.baseline_error, 0.90);
          const double ref50 = percentile(statistics.refined_error, 0.50);
          const double ref90 = percentile(statistics.refined_error, 0.90);
          worst_baseline_p50 = std::max(worst_baseline_p50, base50);
          worst_refined_p50 = std::max(worst_refined_p50, ref50);
          const std::string label = std::to_string(static_cast<int>(length)) + "x" +
                                    std::to_string(static_cast<int>(width));
          check(ref50 <= 0.30, "refined p50 must stay below 0.30 px (" + label + ")");
          check(ref50 <= 0.70 * base50, "refined p50 must beat minAreaRect by 30% (" + label + ")");
          check(ref90 <= base90, "refined p90 must be at least as good as minAreaRect (" +
                                    label + ")");
          check(statistics.refined >= static_cast<int>(0.5 * statistics.baseline_valid),
                "refine should not fall back on most clean bars (" + label + ")");
        }
      }
    }

    // 极端细条 + 强噪声：1 px 宽 / 12 px 长不应崩溃；失败时必须原样回退。
    {
      TrialConfig config;
      config.length = 12.0f;
      config.width = 1.0f;
      config.render.noise_sigma = 3.5f;
      const CellStatistics statistics = run_cell(config, 4242);
      std::printf("\n极端细条 12x1 px（噪声 3.5 DN，阈值 70）：基线有效 %d/%d，精修成功 %d/%d，"
                  "基线 p50 %.3f px，精修 p50 %.3f px\n",
                  statistics.baseline_valid, statistics.trials, statistics.refined,
                  statistics.baseline_valid, percentile(statistics.baseline_error, 0.50),
                  percentile(statistics.refined_error, 0.50));
      for (const auto& entry : statistics.fallback_reasons)
        std::printf("  回退原因 %-14s %d 帧（端点原样保留）\n", entry.first.c_str(), entry.second);
      check(statistics.refined > 0, "12x1 px bar should still refine on average");
      check(percentile(statistics.refined_error, 0.50) <= 0.35,
            "12x1 px refined p50 must stay below 0.35 px");
    }

    // fail-safe：关闭开关时端点必须与输入完全一致。
    {
      LightBarRefineOptions disabled;
      disabled.enabled = false;
      cv::Mat difference = cv::Mat::ones(32, 32, CV_8UC1) * 120;
      const cv::Point2f center(16.0f, 16.0f), direction(0.0f, 1.0f);
      const auto result = refine_lightbar_endpoints(difference, center, direction, 12.0f, 2.0f,
                                                    disabled);
      check(result.status == LightBarRefineStatus::kDisabled, "disabled switch must report disabled");
      check(result.top == center - direction * 6.0f && result.bottom == center + direction * 6.0f,
            "disabled switch must return the input endpoints unchanged");
      check(result.length == 12.0f, "disabled switch must return the input length");
    }

    // fail-safe：窗口越界（贴 ROI 边）必须回退，且端点与输入一致。
    {
      LightBarRefineOptions enabled;
      enabled.enabled = true;
      cv::Mat difference = cv::Mat::zeros(24, 24, CV_8UC1);
      const cv::Point2f center(2.5f, 12.0f), direction(0.0f, 1.0f);
      const auto result = refine_lightbar_endpoints(difference, center, direction, 12.0f, 2.0f,
                                                    enabled);
      check(result.status == LightBarRefineStatus::kOutOfBounds, "edge bar must fall back");
      check(result.refined() == false && result.length == 12.0f, "fallback keeps input geometry");
      check(result.top == center - direction * 6.0f && result.bottom == center + direction * 6.0f,
            "fallback endpoints equal the input endpoints");
    }

    // fail-safe：整幅均匀（无灯条）不能精修。
    {
      LightBarRefineOptions enabled;
      enabled.enabled = true;
      cv::Mat difference = cv::Mat::ones(64, 64, CV_8UC1) * 40;
      const cv::Point2f center(32.0f, 32.0f), direction(0.0f, 1.0f);
      const auto result = refine_lightbar_endpoints(difference, center, direction, 20.0f, 2.0f,
                                                    enabled);
      check(!result.refined(), "flat profile must not be refined");
      check(result.top == center - direction * 10.0f && result.bottom == center + direction * 10.0f,
            "flat profile fallback endpoints equal the input endpoints");
    }

    // 亮度呼吸（LED 渲染亮度差接近 2 倍）：端点应基本不动。二值化阈值固定，
    // 亮度一变边界就跟着动——这是现场 1.88 px 竖直抖动的主要机制。
    {
      TrialConfig config;
      config.length = 20.0f;
      config.width = 2.0f;
      std::vector<double> base_bright, base_dim, ref_bright, ref_dim;
      std::mt19937 rng(77);
      std::uniform_real_distribution<double> phase(-0.5, 0.5);
      LightBarRefineOptions refine_options;
      refine_options.enabled = true;
      for (int trial = 0; trial < 40; ++trial) {
        Bar truth;
        truth.center = {128.0f + static_cast<float>(phase(rng)),
                        128.0f + static_cast<float>(phase(rng))};
        const double angle = 0.15;
        truth.axis = {static_cast<float>(std::sin(angle)), static_cast<float>(std::cos(angle))};
        truth.length = config.length;
        truth.width = config.width;
        for (float scale : {1.0f, 0.55f}) {
          const cv::Mat frame = render_frame(256, 256, truth, config.render, scale, rng);
          const cv::Mat difference = difference_image(frame);
          const Estimate baseline = min_area_rect_endpoints(difference, 70);
          const Estimate refined = refined_endpoints(difference, 70, refine_options, nullptr);
          const bool bright = scale > 0.9f;
          if (baseline.valid)
            (bright ? base_bright : base_dim).push_back(cv::norm(baseline.bottom - baseline.top));
          if (refined.valid)
            (bright ? ref_bright : ref_dim).push_back(cv::norm(refined.bottom - refined.top));
        }
      }
      auto mean = [](const std::vector<double>& values) {
        return values.empty() ? 0.0
                              : std::accumulate(values.begin(), values.end(), 0.0) /
                                    static_cast<double>(values.size());
      };
      const double base_shift = mean(base_dim) - mean(base_bright);
      const double ref_shift = mean(ref_dim) - mean(ref_bright);
      std::printf("亮度呼吸（峰值 x1.0 vs x0.55，20x2 px）：minAreaRect 长度 %.3f -> %.3f px"
                  "（变化 %+.3f）；精修长度 %.3f -> %.3f px（变化 %+.3f）\n",
                  mean(base_bright), mean(base_dim), base_shift, mean(ref_bright), mean(ref_dim),
                  ref_shift);
      check(std::abs(ref_shift) < 0.20 && std::abs(ref_shift) < std::abs(base_shift),
            "refined length must be almost independent of LED brightness");
    }

    std::printf("\n最差格：minAreaRect p50 %.3f px -> 精修 p50 %.3f px\n", worst_baseline_p50,
                worst_refined_p50);
    std::printf("PASS lightbar subpixel refinement: endpoint error, extreme thin bar fallback, "
                "fail-safe identity\n");
    return 0;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
