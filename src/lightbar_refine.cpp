#include "lightbar_refine.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace training {
namespace {

float pixel_at(const cv::Mat& image, int x, int y) {
  return image.depth() == CV_32F ? image.at<float>(y, x)
                                 : static_cast<float>(image.at<uchar>(y, x));
}

// 双线性采样。坐标由调用方保证落在图像内（窗口越界在采样前就整体回退）。
float sample_bilinear(const cv::Mat& image, float x, float y) {
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  const int x1 = std::min(x0 + 1, image.cols - 1);
  const int y1 = std::min(y0 + 1, image.rows - 1);
  const float fx = x - static_cast<float>(x0);
  const float fy = y - static_cast<float>(y0);
  const float top = pixel_at(image, x0, y0) * (1.0f - fx) + pixel_at(image, x1, y0) * fx;
  const float bottom = pixel_at(image, x0, y1) * (1.0f - fx) + pixel_at(image, x1, y1) * fx;
  return top * (1.0f - fy) + bottom * fy;
}

float median_of(const std::vector<float>& values, std::size_t begin, std::size_t end) {
  begin = std::min(begin, values.size());
  end = std::min(end, values.size());
  if (begin >= end) return 0.0f;
  std::vector<float> window(values.begin() + static_cast<std::ptrdiff_t>(begin),
                            values.begin() + static_cast<std::ptrdiff_t>(end));
  const std::size_t middle = window.size() / 2;
  std::nth_element(window.begin(), window.begin() + static_cast<std::ptrdiff_t>(middle), window.end());
  return window[middle];
}

struct Crossing {
  bool found = false;
  float t = 0.0f;
};

// 从剖面中心向外找"峰值 50% 与局部背景"的第一个交点，并在相邻两个采样点之间线性插值。
Crossing find_crossing(const std::vector<float>& profile, int center_index, int step,
                       float t0, float ds, float threshold) {
  const int count = static_cast<int>(profile.size());
  if (center_index < 0 || center_index >= count) return {};
  // 中轴必须真的在亮条上，否则（例如 minAreaRect 中心落在两条粘连灯条之间）不精修。
  if (profile[center_index] < threshold) return {};
  int previous = center_index;
  for (int i = center_index + step; i >= 0 && i < count; i += step) {
    if (profile[i] < threshold) {
      const float high = profile[previous];
      const float low = profile[i];
      const float denominator = high - low;
      const float fraction = denominator > 1e-6f ? (high - threshold) / denominator : 0.5f;
      return {true, t0 + (static_cast<float>(previous) +
                          static_cast<float>(step) * std::clamp(fraction, 0.0f, 1.0f)) * ds};
    }
    previous = i;
  }
  return {};
}

}  // namespace

const char* lightbar_refine_status_text(LightBarRefineStatus status) {
  switch (status) {
    case LightBarRefineStatus::kRefined: return "refined";
    case LightBarRefineStatus::kDisabled: return "disabled";
    case LightBarRefineStatus::kEmptyImage: return "empty_image";
    case LightBarRefineStatus::kInvalidGeometry: return "invalid_geometry";
    case LightBarRefineStatus::kOutOfBounds: return "out_of_bounds";
    case LightBarRefineStatus::kWeakContrast: return "weak_contrast";
    case LightBarRefineStatus::kNoEdge: return "no_edge";
    case LightBarRefineStatus::kLengthRejected: return "length_rejected";
  }
  return "unknown";
}

LightBarRefineResult refine_lightbar_endpoints(const cv::Mat& difference,
                                               const cv::Point2f& center,
                                               const cv::Point2f& direction, float length,
                                               float width,
                                               const LightBarRefineOptions& options) {
  LightBarRefineResult result;
  result.length = length;
  // 方向先归一化，回退端点也用它——即使调用方传进来的是非单位向量，回退的
  // top/bottom 仍然是正确的 minAreaRect 端点。
  const float direction_norm = static_cast<float>(cv::norm(direction));
  if (!std::isfinite(direction.x) || !std::isfinite(direction.y) ||
      !std::isfinite(direction_norm) || direction_norm < 1e-6f) {
    result.top = center;
    result.bottom = center;
    result.status = LightBarRefineStatus::kInvalidGeometry;
    return result;
  }
  const cv::Point2f axis = direction * (1.0f / direction_norm);
  result.top = center - axis * (length * 0.5f);
  result.bottom = center + axis * (length * 0.5f);

  if (!options.enabled) {
    result.status = LightBarRefineStatus::kDisabled;
    return result;
  }
  if (difference.empty() ||
      (difference.depth() != CV_8U && difference.depth() != CV_32F) ||
      difference.channels() != 1) {
    result.status = LightBarRefineStatus::kEmptyImage;
    return result;
  }
  if (!std::isfinite(length) || length < options.min_length_px) {
    result.status = LightBarRefineStatus::kInvalidGeometry;
    return result;
  }

  const cv::Point2f normal(-axis.y, axis.x);
  const float step = std::clamp(options.axis_step_px, 0.05f, 1.0f);
  const int lateral_samples = std::clamp(options.width_samples, 1, 15);
  // 细条（1–2 px 宽）横向只取很窄的一束：窗口比灯条宽太多会把峰值摊薄，
  // 端点亮斑衰减的差异也会被平均掉。
  const float half_width = std::min(options.half_width_px, std::max(0.5f, 0.5f * width));
  // 二值化掩膜每帧可能长 1–2 px（光晕呼吸），剖面必须在 minAreaRect 长度之外多看
  // 一段，否则"掩膜偏长"时 50% 交点会落在窗口外。
  const float margin = std::max(4.0f, 0.30f * length);
  const float half_window = 0.5f * length + margin;
  int count = static_cast<int>(std::ceil(2.0f * half_window / step)) + 1;
  if (count < 9) {
    result.status = LightBarRefineStatus::kInvalidGeometry;
    return result;
  }
  if (count % 2 == 0) ++count;  // 保证正中一个采样点（t=0），左右对称
  const float ds = 2.0f * half_window / static_cast<float>(count - 1);
  const float t0 = -half_window;

  // 采样窗口的外接框：越界（ROI 贴边）直接回退，避免把裁剪边界当成灯条边缘。
  const float reach = half_window + half_width + 1.5f;
  const float min_x = center.x - reach;
  const float max_x = center.x + reach;
  const float min_y = center.y - reach;
  const float max_y = center.y + reach;
  if (min_x < 0.0f || min_y < 0.0f || max_x > static_cast<float>(difference.cols - 1) ||
      max_y > static_cast<float>(difference.rows - 1)) {
    result.status = LightBarRefineStatus::kOutOfBounds;
    return result;
  }

  std::vector<float> profile(static_cast<std::size_t>(count), 0.0f);
  for (int i = 0; i < count; ++i) {
    const float t = t0 + static_cast<float>(i) * ds;
    const cv::Point2f base = center + axis * t;
    float sum = 0.0f;
    for (int j = 0; j < lateral_samples; ++j) {
      const float fraction = lateral_samples == 1
                                 ? 0.0f
                                 : 2.0f * static_cast<float>(j) /
                                           static_cast<float>(lateral_samples - 1) - 1.0f;
      const cv::Point2f point = base + normal * (fraction * half_width);
      sum += sample_bilinear(difference, point.x, point.y);
    }
    profile[static_cast<std::size_t>(i)] = sum / static_cast<float>(lateral_samples);
  }

  // 中心平台峰值：只取 |t| <= 0.30*length 的中段，避开两端光晕。
  const int center_index = count / 2;
  const int plateau = std::max(2, static_cast<int>(0.30f * length / ds));
  float peak = 0.0f;
  for (int i = std::max(0, center_index - plateau);
       i <= std::min(count - 1, center_index + plateau); ++i)
    peak = std::max(peak, profile[static_cast<std::size_t>(i)]);
  const std::size_t background_window =
      static_cast<std::size_t>(std::clamp(count / 10, 2, 8));
  const float background_left = median_of(profile, 0, background_window);
  const float background_right = median_of(profile, static_cast<std::size_t>(count) -
                                                        background_window,
                                           static_cast<std::size_t>(count));
  const float contrast_left = peak - background_left;
  const float contrast_right = peak - background_right;
  result.contrast = std::min(contrast_left, contrast_right);
  // 至少要比局部背景高一个门限，并且两侧都要有可分辨的落差。
  if (contrast_left < options.min_contrast || contrast_right < options.min_contrast ||
      peak <= 0.0f) {
    result.status = LightBarRefineStatus::kWeakContrast;
    return result;
  }

  // 50% 交点：对整体亮度缩放不敏感（LED 亮度逐帧呼吸时端点不动）。
  const float half_level_left = background_left + 0.5f * contrast_left;
  const float half_level_right = background_right + 0.5f * contrast_right;
  const Crossing rise =
      find_crossing(profile, center_index, -1, t0, ds, half_level_left);
  const Crossing fall =
      find_crossing(profile, center_index, +1, t0, ds, half_level_right);
  if (!rise.found || !fall.found || !(rise.t < 0.0f) || !(fall.t > 0.0f)) {
    result.status = LightBarRefineStatus::kNoEdge;
    return result;
  }

  const float half_length = 0.5f * length;
  const float shift_top = std::abs(rise.t + half_length);
  const float shift_bottom = std::abs(fall.t - half_length);
  const float refined_length = fall.t - rise.t;
  if (shift_top > options.max_endpoint_shift_px ||
      shift_bottom > options.max_endpoint_shift_px ||
      refined_length < std::max(4.0f, options.min_length_scale * length) ||
      refined_length > options.max_length_scale * length + 4.0f) {
    result.status = LightBarRefineStatus::kLengthRejected;
    return result;
  }

  result.top = center + axis * rise.t;
  result.bottom = center + axis * fall.t;
  result.length = refined_length;
  result.status = LightBarRefineStatus::kRefined;
  return result;
}


// ---------------------------------------------------------------------------
// 粘连灯条分割 v2：横向（垂直长轴）1D 灰度剖面双峰分割
// ---------------------------------------------------------------------------
SplitMergedResult split_merged_lightbar(const cv::Mat& difference, const cv::Point2f& center,
                                        const cv::Point2f& direction, float length, float width,
                                        const SplitMergedOptions& options) {
  SplitMergedResult result;
  if (!options.enabled) return result;
  if (difference.empty() || difference.type() != CV_8UC1 || !std::isfinite(length) ||
      !std::isfinite(width) || length < 6.0f || width < 3.0f || width > 64.0f)
    return result;
  const float direction_norm = static_cast<float>(cv::norm(direction));
  if (!std::isfinite(direction_norm) || direction_norm < 1e-6f) return result;
  const cv::Point2f axis = direction * (1.0f / direction_norm);
  const cv::Point2f normal(-axis.y, axis.x);
  const float across_step = std::clamp(options.across_step_px, 0.05f, 0.5f);
  const float axis_step = std::clamp(options.axis_step_px, 0.1f, 0.75f);
  const float half_across = 0.5f * width + 3.0f;
  const int count = static_cast<int>(std::ceil(2.0f * half_across / across_step)) + 1;
  if (count < 7 || count > 320) return result;
  const float across0 = -half_across;
  const float along_half = std::max(3.0f, 0.42f * length);
  const int along_count = std::max(2, static_cast<int>(std::ceil(2.0f * along_half / axis_step)) + 1);
  const float along_step = 2.0f * along_half / static_cast<float>(along_count - 1);

  // 采样窗口越界整体回退（ROI 贴边时贴边像素不可信）。
  const float reach = along_half + half_across + 2.0f;
  if (center.x - reach < 0.0f || center.y - reach < 0.0f ||
      center.x + reach > static_cast<float>(difference.cols - 1) ||
      center.y + reach > static_cast<float>(difference.rows - 1))
    return result;

  std::vector<float> profile(static_cast<std::size_t>(count), 0.0f);
  for (int i = 0; i < count; ++i) {
    const float across = across0 + static_cast<float>(i) * across_step;
    float sum = 0.0f;
    for (int k = 0; k < along_count; ++k) {
      const float along = -along_half + static_cast<float>(k) * along_step;
      const cv::Point2f point = center + normal * across + axis * along;
      sum += sample_bilinear(difference, point.x, point.y);
    }
    profile[static_cast<std::size_t>(i)] = sum / static_cast<float>(along_count);
  }
  // 3 点平滑（抑制量化锯齿对峰谷定位的影响）。
  std::vector<float> smooth(profile.size(), 0.0f);
  for (std::size_t i = 0; i < profile.size(); ++i) {
    const float left = profile[i > 0 ? i - 1 : 0];
    const float right = profile[i + 1 < profile.size() ? i + 1 : profile.size() - 1];
    smooth[i] = 0.25f * left + 0.5f * profile[i] + 0.25f * right;
  }
  // 背景取两端各 15% 的中值，峰高 = 剖面 - 背景。
  const std::size_t edge = std::max<std::size_t>(2, profile.size() * 15 / 100);
  const float background = 0.5f * (median_of(smooth, 0, edge) +
                                   median_of(smooth, smooth.size() - edge, smooth.size()));
  std::vector<float> amplitude(smooth.size(), 0.0f);
  for (std::size_t i = 0; i < smooth.size(); ++i) amplitude[i] = smooth[i] - background;
  // 找局部极大值。
  std::vector<int> peaks;
  for (int i = 1; i + 1 < count; ++i) {
    if (amplitude[static_cast<std::size_t>(i)] > amplitude[static_cast<std::size_t>(i - 1)] &&
        amplitude[static_cast<std::size_t>(i)] >= amplitude[static_cast<std::size_t>(i + 1)] &&
        amplitude[static_cast<std::size_t>(i)] >= options.min_contrast)
      peaks.push_back(i);
  }
  if (peaks.size() < 2) return result;
  std::sort(peaks.begin(), peaks.end(), [&](int a, int b) {
    return amplitude[static_cast<std::size_t>(a)] > amplitude[static_cast<std::size_t>(b)];
  });
  int best_a = -1;
  int best_b = -1;
  float best_score = -1.0f;
  for (std::size_t i = 0; i < peaks.size(); ++i) {
    for (std::size_t j = i + 1; j < peaks.size(); ++j) {
      const int a = std::min(peaks[i], peaks[j]);
      const int b = std::max(peaks[i], peaks[j]);
      const float separation_px = static_cast<float>(b - a) * across_step;
      if (separation_px < options.min_peak_separation_px ||
          separation_px > width + 2.0f * across_step)
        continue;
      const float amp_a = amplitude[static_cast<std::size_t>(peaks[i])];
      const float amp_b = amplitude[static_cast<std::size_t>(peaks[j])];
      const float peak_ratio = std::min(amp_a, amp_b) / std::max(amp_a, amp_b);
      float valley = amplitude[static_cast<std::size_t>(a)];
      for (int k = a + 1; k < b; ++k)
        valley = std::min(valley, amplitude[static_cast<std::size_t>(k)]);
      const float valley_ratio = valley / std::max(1e-3f, std::min(amp_a, amp_b));
      const float score = peak_ratio * (1.0f - std::clamp(valley_ratio, 0.0f, 1.0f));
      if (score > best_score) {
        best_score = score;
        best_a = a;
        best_b = b;
      }
    }
  }
  if (best_a < 0) return result;
  const float amp_a = amplitude[static_cast<std::size_t>(best_a)];
  const float amp_b = amplitude[static_cast<std::size_t>(best_b)];
  const float peak_ratio = std::min(amp_a, amp_b) / std::max(amp_a, amp_b);
  float valley = amplitude[static_cast<std::size_t>(best_a)];
  for (int k = best_a + 1; k < best_b; ++k)
    valley = std::min(valley, amplitude[static_cast<std::size_t>(k)]);
  const float valley_ratio = valley / std::max(1e-3f, std::min(amp_a, amp_b));
  const float separation_px = static_cast<float>(best_b - best_a) * across_step;
  result.peak_ratio = peak_ratio;
  result.valley_ratio = valley_ratio;
  result.peak_separation_px = separation_px;
  if (peak_ratio < options.min_peak_ratio || valley_ratio > options.max_valley_ratio)
    return result;
  // 置信度：双峰均足够亮 * 峰高均衡 * 谷足够深 * 分离度适中。
  const float brightness = std::clamp(std::min(amp_a, amp_b) / 60.0f, 0.0f, 1.0f);
  const float balance = peak_ratio;
  const float depth = std::clamp(1.0f - valley_ratio, 0.0f, 1.0f);
  const float separation = std::clamp(separation_px / std::max(1.0f, 0.5f * width), 0.0f, 1.0f);
  result.confidence = brightness * balance * depth * separation;
  const int peak_index[2] = {best_a, best_b};
  for (int bar = 0; bar < 2; ++bar) {
    const float across = across0 + static_cast<float>(peak_index[bar]) * across_step;
    // 每段灯条沿长轴的 50% 交点：在 own center 上做窄横向平均（±0.8px），
    // 避免把相邻灯条的信号平均进来。
    const cv::Point2f bar_center = center + normal * across;
    const float lateral = std::min(1.0f, 0.5f * width * 0.35f);
    const int axis_samples = std::max(9, static_cast<int>(std::ceil(2.0f * (0.5f * length + 5.0f) /
                                                                  std::clamp(options.axis_step_px,
                                                                             0.05f, 0.5f))));
    std::vector<float> axis_profile(static_cast<std::size_t>(axis_samples), 0.0f);
    const float half_window = 0.5f * length + 5.0f;
    const float ds = 2.0f * half_window / static_cast<float>(axis_samples - 1);
    for (int k = 0; k < axis_samples; ++k) {
      const float t = -half_window + static_cast<float>(k) * ds;
      float sum = 0.0f;
      for (int m = 0; m < 3; ++m) {
        const float offset = (static_cast<float>(m) - 1.0f) * lateral;
        const cv::Point2f point = bar_center + axis * t + normal * offset;
        sum += sample_bilinear(difference, point.x, point.y);
      }
      axis_profile[static_cast<std::size_t>(k)] = sum / 3.0f;
    }
    const std::size_t edge_a = std::max<std::size_t>(2, axis_profile.size() * 12 / 100);
    const float bg = 0.5f * (median_of(axis_profile, 0, edge_a) +
                             median_of(axis_profile, axis_profile.size() - edge_a,
                                       axis_profile.size()));
    float peak = 0.0f;
    const int center_index = axis_samples / 2;
    for (int k = std::max(0, center_index - axis_samples / 6);
         k <= std::min(axis_samples - 1, center_index + axis_samples / 6); ++k)
      peak = std::max(peak, axis_profile[static_cast<std::size_t>(k)]);
    if (peak - bg < options.min_contrast * 0.6f) return result;
    const float level = bg + 0.5f * (peak - bg);
    int rise = -1;
    int fall = -1;
    for (int k = center_index; k >= 0; --k) {
      if (axis_profile[static_cast<std::size_t>(k)] < level) {
        rise = k;
        break;
      }
    }
    for (int k = center_index; k < axis_samples; ++k) {
      if (axis_profile[static_cast<std::size_t>(k)] < level) {
        fall = k;
        break;
      }
    }
    if (rise < 0 || fall < 0 || fall <= rise) return result;
    const float t_top = -half_window + static_cast<float>(rise) * ds;
    const float t_bottom = -half_window + static_cast<float>(fall) * ds;
    const float bar_length = t_bottom - t_top;
    if (!std::isfinite(bar_length) || bar_length < 0.35f * length ||
        bar_length > 1.25f * length + 4.0f)
      return result;
    result.center[bar] = bar_center + axis * (0.5f * (t_top + t_bottom));
    result.top[bar] = bar_center + axis * t_top;
    result.bottom[bar] = bar_center + axis * t_bottom;
    result.length[bar] = bar_length;
  }
  result.ok = result.confidence > 0.08f;
  return result;
}
}  // namespace training
