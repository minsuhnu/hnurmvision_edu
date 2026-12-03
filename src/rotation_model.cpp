#include "rotation_model.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

#ifdef ROTATION_DEBUG
#include <cstdio>
#define ROT_DBG(...) std::fprintf(stderr, __VA_ARGS__)
#else
#define ROT_DBG(...) do {} while (0)
#endif

namespace training {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = kPi / 2.0;
const std::size_t kMaxSamples = 600;

double wrap_pi(double angle) { return std::remainder(angle, 2.0 * kPi); }
bool finite3(const Eigen::Vector3d& v) { return v.allFinite(); }

// 水平面内与 v 垂直的单位向量（右手系，z 向上）。
Eigen::Vector3d perpendicular(const Eigen::Vector3d& v) { return {-v.y(), v.x(), 0.0}; }

}  // namespace

Eigen::Vector3d RotationEstimate::slot_center(double dt, int slot) const {
  // W7: per-slot phase/radius correction is a no-op unless `per_slot_valid` (default
  // false = bit-identical to the baseline implementation).
  const double angle = slot_phase_corrected(phase, omega, dt, slot);
  // phi=0 表示板心在"转轴靠近枪口的一侧"（正对）。los 指向转轴。
  Eigen::Vector3d offset = -std::cos(angle) * los + std::sin(angle) * lateral;
  offset.z() = 0.0;
  return center + slot_radius(slot) * offset +
         Eigen::Vector3d(0.0, 0.0, height[static_cast<std::size_t>(((slot % 4) + 4) % 4)]);
}

Eigen::Vector3d RotationEstimate::slot_normal(double dt, int slot) const {
  const double angle = slot_phase_corrected(phase, omega, dt, slot);
  Eigen::Vector3d normal = -std::cos(angle) * los + std::sin(angle) * lateral;
  normal.z() = 0.0;
  if (normal_tilt) {
    // 小板外法线向上倾斜 15°（vehicle.glb 安装角）。只改朝向评分用的法线，
    // 位置仍用水平径向；默认关闭，行为与旧实现一致。
    const double horizontal = std::sqrt(std::max(0.0, 1.0 - kArmorNormalTilt * kArmorNormalTilt));
    normal = horizontal * normal;
    normal.z() = kArmorNormalTilt;
  }
  return normal;
}

double RotationEstimate::facing(double dt, int slot, const Eigen::Vector3d& origin) const {
  const Eigen::Vector3d center_at = slot_center(dt, slot);
  const Eigen::Vector3d to_plate = center_at - origin;
  const double distance = to_plate.norm();
  if (!(distance > 1e-6) || !std::isfinite(distance)) return -1.0;
  return slot_normal(dt, slot).dot(-to_plate / distance);
}

int RotationEstimate::best_slot(double dt, const Eigen::Vector3d& origin, double* facing_out) const {
  int best = 0;
  double best_facing = -2.0;
  for (int slot = 0; slot < 4; ++slot) {
    const double value = facing(dt, slot, origin);
    if (value > best_facing) {
      best_facing = value;
      best = slot;
    }
  }
  if (facing_out) *facing_out = best_facing;
  return best;
}

Eigen::Vector3d RotationEstimate::slot_velocity(double dt, int slot) const {
  const double angle = slot_phase(phase, omega, dt, slot);
  // d/dt[-cos(a) los + sin(a) lat] = omega * (sin(a) los + cos(a) lat)
  Eigen::Vector3d tangent = std::sin(angle) * los + std::cos(angle) * lateral;
  tangent.z() = 0.0;
  return omega * radius * tangent;
}

namespace {
double env_double(const char* name, double current) {
  const char* text = std::getenv(name);
  if (text == nullptr || *text == '\0') return current;
  char* end = nullptr;
  const double parsed = std::strtod(text, &end);
  if (end == text || !std::isfinite(parsed)) return current;
  return parsed;
}
bool env_flag(const char* name, bool current) {
  const char* text = std::getenv(name);
  if (text == nullptr || *text == '\0') return current;
  return std::atoi(text) != 0;
}
}  // namespace

void RotationEstimator::configure(const RotationParameters& parameters) {
  parameters_ = parameters;
  // W7 A/B switches: defaults equal the frozen baseline; env can enable each item
  // without touching configs/ (which the lead owns).
  parameters_.robust_outlier_trim =
      env_flag("RM_ROTATION_ROBUST_OUTLIER", parameters_.robust_outlier_trim);
  parameters_.mad_refit = env_flag("RM_ROTATION_MAD_REFIT", parameters_.mad_refit);
  parameters_.omega_grid_step =
      std::clamp(env_double("RM_ROTATION_OMEGA_STEP", parameters_.omega_grid_step), 0.05, 1.0);
  parameters_.weighted_phase_ls =
      env_flag("RM_ROTATION_WEIGHTED", parameters_.weighted_phase_ls);
  parameters_.per_slot_correction =
      env_flag("RM_ROTATION_PER_SLOT", parameters_.per_slot_correction);
  parameters_.unseen_slot_height_mean =
      env_flag("RM_ROTATION_UNSEEN_HEIGHT", parameters_.unseen_slot_height_mean);
  parameters_.normal_tilt_correction =
      env_flag("RM_ROTATION_NORMAL_TILT", parameters_.normal_tilt_correction);
  reset();
}

void RotationEstimator::reset() {
  samples_.clear();
  current_.reset();
  last_slot_ = 0;
  last_reason_.clear();
}

void RotationEstimator::trim(double newest) {
  while (samples_.size() > kMaxSamples) samples_.pop_front();
  while (!samples_.empty() && newest - samples_.front().t > parameters_.window_s)
    samples_.pop_front();
  // 序列中断（漏检/失锁超过 max_gap）之前的旧样本不再代表同一段旋转。
  std::size_t start = 0;
  for (std::size_t i = 1; i < samples_.size(); ++i)
    if (samples_[i].t - samples_[i - 1].t > parameters_.max_gap_s) start = i;
  for (std::size_t i = 0; i < start; ++i) samples_.pop_front();
}

void RotationEstimator::observe(double t, const Eigen::Vector3d& position,
                                const Eigen::Vector3d& normal) {
  if (!parameters_.enabled || !std::isfinite(t) || !finite3(position) || !finite3(normal)) return;
  if (normal.norm() < 0.5) return;
  if (!samples_.empty() && t <= samples_.back().t) return;
  Sample sample;
  sample.t = t;
  sample.position = position;
  sample.normal = normal.normalized();
  samples_.push_back(sample);
  trim(t);
  recompute();
}

void RotationEstimator::recompute() {
  const RotationParameters& p = parameters_;
  // 用指针而不是 optional 副本：既避免 -Wmaybe-uninitialized 误报，也省一次拷贝。
  const RotationEstimate* previous = current_ ? &*current_ : nullptr;
  current_.reset();
  // W5：诊断原因每帧重置。旧实现只在部分分支写 last_reason_（成功时清空），
  // 其余早退路径会把上一帧的原因"粘"在日志里，A/B 时无法按原因归因。
  last_reason_.clear();
  if (!p.enabled || samples_.size() < static_cast<std::size_t>(std::max(4, p.min_samples))) {
    last_reason_ = p.enabled ? "few_samples" : "disabled";
    return;
  }
  const double span = samples_.back().t - samples_.front().t;
  if (!(span >= p.min_window_s) || !std::isfinite(span)) {
    last_reason_ = "short_span";
    return;
  }

  // ---- 1a) 距离一致性预筛（W5，可选；默认关闭 = 旧行为） ----
  // 仿真场地里的灯具/围挡/其它机器人会被配成"装甲板"并通过 PnP，假板心落在
  // 8–15 m（2026-11-26 旋转靶 aim.jsonl 实测 153/3053 帧，角点仅 ~9 px）。这些
  // 坏观测让整窗 phase_residual 冲到 0.17–0.21 rad 被 8° 门限拒绝。旋转靶的板心
  // 水平距离在一个窗口内几乎不变（横向 ±0.15 m 只贡献 ≤2 cm 径向变化），用
  // |p_xy| 的中位值偏差就能识别。注意不要用"沿视线深度"：它依赖尚未估计的 los，
  // 坏观测会把圆周均值的 los 拉偏 ~1.8°，4.5 m 上就是 14 cm 横向偏置，整窗拟合
  // 直接崩掉（合成测试复现）；先剔除再算参考方向，los 也更准。
  std::vector<Sample> used;
  used.reserve(samples_.size());
  if (p.max_depth_deviation_m > 0.0) {
    std::vector<double> ranges;
    ranges.reserve(samples_.size());
    for (const auto& s : samples_) {
      const double range = std::hypot(s.position.x(), s.position.y());
      if (range > 0.5 && std::isfinite(range)) ranges.push_back(range);
    }
    if (ranges.size() >= 4) {
      const std::size_t middle = ranges.size() / 2;
      std::nth_element(ranges.begin(), ranges.begin() + middle, ranges.end());
      const double median_range = ranges[middle];
      if (std::isfinite(median_range) && median_range > 0.5) {
        for (const auto& s : samples_) {
          const double range = std::hypot(s.position.x(), s.position.y());
          if (std::isfinite(range) &&
              std::abs(range - median_range) <= p.max_depth_deviation_m)
            used.push_back(s);
        }
        if (used.size() < static_cast<std::size_t>(std::max(4, p.min_samples))) {
          last_reason_ = "few_range_samples";
          ROT_DBG("fail range filter %zu/%zu\n", used.size(), samples_.size());
          return;
        }
      }
    }
  }
  if (used.empty()) used.assign(samples_.begin(), samples_.end());

  // ---- 1) 参考方向：所有观测的水平方位的圆周均值（= 枪口→转轴方向） ----
  double sum_x = 0.0, sum_y = 0.0, sum_range = 0.0;
  int count = 0;
  for (const auto& s : used) {
    const double range = std::hypot(s.position.x(), s.position.y());
    if (!(range > 0.5) || !std::isfinite(range)) continue;
    sum_x += s.position.x() / range;
    sum_y += s.position.y() / range;
    sum_range += range;
    ++count;
  }
  if (count < static_cast<int>(used.size() / 2)) {
    last_reason_ = "few_samples";
    ROT_DBG("fail count %d/%zu\n", count, used.size());
    return;
  }
  const double norm = std::hypot(sum_x, sum_y);
  if (!(norm > 1e-6)) {
    last_reason_ = "bad_reference";
    return;
  }
  RotationEstimate estimate;
  estimate.los = Eigen::Vector3d(sum_x / norm, sum_y / norm, 0.0);
  estimate.lateral = perpendicular(estimate.los);
  const double mean_range = sum_range / count;
  if (!(mean_range > 0.5) || !std::isfinite(mean_range)) { last_reason_ = "bad_range"; ROT_DBG("fail range\n"); return; }
  double radius = std::clamp(p.nominal_radius, p.radius_min, p.radius_max);
  if (previous && previous->valid) radius = previous->radius;

  // ---- 2) 方位角 → 相位：sin(phi) = delta * d0 / R ----
  struct PhaseSample {
    double t;
    double phi;
    double lateral_offset;
    double depth;
    double z;
    Eigen::Vector3d position;
  };
  std::vector<PhaseSample> phases;
  phases.reserve(used.size());
  for (const auto& s : used) {
    const double depth = s.position.dot(estimate.los);
    const double lateral = s.position.dot(estimate.lateral);
    if (!(depth > 0.5)) continue;
    const double delta = std::atan2(lateral, depth);
    const double sine = std::clamp(delta * depth / radius, -1.0, 1.0);
    phases.push_back({s.t, std::asin(sine), lateral, depth, s.position.z(), s.position});
  }
  if (phases.size() < static_cast<std::size_t>(std::max(6, p.min_samples / 2))) {
    last_reason_ = "few_phases";
    ROT_DBG("fail phases %zu\n", phases.size());
    return;
  }
  // ---- 2b) 圆内一致性预筛（W5，可选；默认关闭 = 旧行为）----
  // 刚性旋转靶的板心必然在半径 R 的圆上；|横向偏移| > ratio*R 的观测只能是坏
  // PnP 支解/跨板伪配对。只把圆内样本送进后续拟合，拟合与门限保持不变。
  // 注意：单独开它不够——平移靶的"小圆弧段"也能拟合通过（离线复算平移靶冒
  // 6–16% 伪 valid），必须配合下面的 max_lateral_outlier_run 连续性判据。
  const std::size_t min_phase_samples =
      static_cast<std::size_t>(std::max(6, p.min_samples / 2));
  if (p.phase_max_lateral_ratio > 0.0 && phases.size() >= 4) {
    const double lateral_limit = radius * p.phase_max_lateral_ratio;
    std::size_t inside = 0;
    int run = 0;
    int max_run = 0;
    std::size_t run_begin = 0, best_run_begin = 0, best_run_end = 0;
    for (std::size_t i = 0; i < phases.size(); ++i) {
      const bool inlier = std::abs(phases[i].lateral_offset) <= lateral_limit;
      if (inlier) {
        ++inside;
        run = 0;
      } else {
        if (run == 0) run_begin = i;
        ++run;
        if (run > max_run) {
          max_run = run;
          best_run_begin = run_begin;
          best_run_end = i + 1;
        }
      }
    }
    if (p.max_lateral_outlier_run > 0 && max_run > p.max_lateral_outlier_run) {
      // W7 鲁棒剔除（默认关 = 旧行为）：越界"连续段"有两种完全不同的来源：
      //   1) 旋转靶上被错关联到跨板伪装甲/停放车辆的坏观测——相邻样本位置逐帧
      //      跳 0.1 m 以上（观测本身不连续）；
      //   2) 平移靶的整段平动——相邻样本位移 = 0.42 m/s × 17 ms ≈ 7 mm，平滑。
      // 只对"逐帧跳变很大"的越界段做样本级剔除；平滑的整段越界仍然整窗拒绝，
      // 保住 W5 对平移靶的负向保护（离线：平移会话 rotation_used 不增加）。
      bool association_garbage = false;
      if (p.robust_outlier_trim && best_run_end > best_run_begin + 1) {
        double jump_sum = 0.0;
        int jump_count = 0;
        for (std::size_t i = best_run_begin + 1; i < best_run_end; ++i) {
          jump_sum += (phases[i].position - phases[i - 1].position).norm();
          ++jump_count;
        }
        const double mean_jump = jump_count > 0 ? jump_sum / jump_count : 0.0;
        std::vector<double> run_lateral;
        double abs_lateral_sum = 0.0;
        for (std::size_t i = best_run_begin; i < best_run_end; ++i) {
          run_lateral.push_back(std::abs(phases[i].lateral_offset));
          abs_lateral_sum += std::abs(phases[i].lateral_offset);
        }
        const double mean_abs_lateral =
            run_lateral.empty() ? 0.0 : abs_lateral_sum / run_lateral.size();
        // 双重判据：坏关联段既逐帧跳变大（>0.15 m），横向偏移也远超圆半径（>2×R）。
        // 平移靶的整段越界是平滑的（~7 mm/帧）且 |横向| ≤ 平动幅度 0.5 m（2.4R 以内），
        // 两条都不满足 → 仍走整窗拒绝，负向保护不变。
        association_garbage = mean_jump > 0.15 && mean_abs_lateral > 2.0 * radius;
      }
      if (!association_garbage) {
        last_reason_ = "lateral_outlier_run";
        ROT_DBG("fail outlier run %d\n", max_run);
        return;
      }
      ROT_DBG("trim outlier run %d mean_jump=%.3f\n", max_run, 0.0);
    }
    std::vector<PhaseSample> inliers;
    inliers.reserve(inside);
    for (const auto& phase : phases)
      if (std::abs(phase.lateral_offset) <= lateral_limit) inliers.push_back(phase);
    if (inliers.size() < min_phase_samples) {
      last_reason_ = "few_phases_inliers";
      ROT_DBG("fail lateral filter %zu/%zu\n", inliers.size(), phases.size());
      return;
    }
    phases.swap(inliers);
  }

  // ---- 3) 相位展开 + 粗角速度：折叠差分在 17 ms 帧间隔上被 PnP 横向噪声
  // （~1 cm → 0.05 rad）放大成 ±3 rad/s，直接取中位数会把分支展开错。这里对
  // 候选角速度做网格搜索：每个候选按它展开，再拟合，取"相位残差最小"的候选
  // （有历史估计时给同类候选更小的惩罚，保持符号/幅值连续）。
  const double phase_span = phases.back().t - phases.front().t;
  if (!(phase_span > 1e-3)) {
    last_reason_ = "short_phase_span";
    return;
  }
  double best_candidate = 0.0;
  double best_score = std::numeric_limits<double>::infinity();
  std::vector<double> unwrapped(phases.size(), 0.0);
  auto unwrap_with = [&](double guess, std::vector<double>& out) {
    out[0] = phases[0].phi;
    for (std::size_t i = 1; i < phases.size(); ++i) {
      const double dt = phases[i].t - phases[i - 1].t;
      const double predicted = out[i - 1] + guess * dt;
      const double branch = std::round((predicted - phases[i].phi) / kHalfPi);
      out[i] = phases[i].phi + branch * kHalfPi;
    }
  };
  auto fit_residual = [&](const std::vector<double>& values, double* omega_out,
                          double* phase_out) {
    const double t0_local = phases.front().t;
    double sum_t = 0, sum_phi = 0, sum_tt = 0, sum_tphi = 0;
    const double n = static_cast<double>(values.size());
    for (std::size_t i = 0; i < values.size(); ++i) {
      const double dt = phases[i].t - t0_local;
      sum_t += dt;
      sum_phi += values[i];
      sum_tt += dt * dt;
      sum_tphi += dt * values[i];
    }
    const double denominator = n * sum_tt - sum_t * sum_t;
    if (!(std::abs(denominator) > 1e-9)) return std::numeric_limits<double>::infinity();
    *omega_out = (n * sum_tphi - sum_t * sum_phi) / denominator;
    *phase_out = (sum_phi - *omega_out * sum_t) / n;
    double sq = 0;
    for (std::size_t i = 0; i < values.size(); ++i) {
      const double residual =
          wrap_pi(values[i] - (*phase_out + *omega_out * (phases[i].t - t0_local)));
      sq += residual * residual;
    }
    return std::sqrt(sq / n);
  };
  std::vector<double> trial(phases.size(), 0.0);
  int accepted_candidates = 0;
  double best_rejected = std::numeric_limits<double>::infinity();
  for (int direction = -1; direction <= 1; direction += 2) {
    for (double magnitude = p.min_rate; magnitude <= p.max_rate + 1e-9;
         magnitude += p.omega_grid_step) {
      const double guess = direction * magnitude;
      unwrap_with(guess, trial);
      double omega_trial = 0, phase_trial = 0;
      double residual = fit_residual(trial, &omega_trial, &phase_trial);
      if (!std::isfinite(residual) || !std::isfinite(omega_trial)) continue;
      best_rejected = std::min(best_rejected, residual);
      // 拟合出来的角速度必须与候选同号同量级，否则分支展开不自洽。
      if (omega_trial * guess <= 0 || std::abs(omega_trial) < p.min_rate * 0.7 ||
          std::abs(omega_trial) > p.max_rate * 1.2)
        continue;
      ++accepted_candidates;
      double score = residual;
      if (previous && previous->valid) {
        score += 0.02 * std::abs(std::abs(omega_trial) - std::abs(previous->omega));
        if (omega_trial * previous->omega > 0) score -= 0.005;
      }
      if (score < best_score) {
        best_score = score;
        best_candidate = omega_trial;
        unwrapped = trial;
      }
    }
  }
  if (!std::isfinite(best_candidate) || !std::isfinite(best_score)) {
    last_reason_ = "no_candidate"; ROT_DBG("fail candidate search n=%zu accepted=%d best_res=%.3f span=%.2f\n", phases.size(),
            accepted_candidates, best_rejected, phase_span);
    return;
  }

  // ---- 4) 相位/角速度最小二乘（带截尾：跨板伪观测/坏 PnP 不参与拟合） ----
  // 伪板心（跨板伪配对的板心落在转轴附近）在方位角上与"正对板"重合，无法靠
  // 单帧几何区分；但它们在整个窗口里不随相位旋转，拟合残差大，用两轮截尾剔除。
  const double t0 = phases.front().t;
  std::vector<char> keep(phases.size(), 1);
  double omega = 0.0, phase0 = 0.0, phase_residual = std::numeric_limits<double>::infinity();
  const double phase0_initial = unwrapped.front();
  (void)phase0_initial;
  // W7 recency weights（默认关）：锚点相位由窗口末端样本主导，降低老样本对
  // 当前相位外推的拖累；权重归一化到均值 1，omega 的无偏性基本不变。
  std::vector<double> sample_weight(phases.size(), 1.0);
  if (p.weighted_phase_ls) {
    const double anchor = phases.back().t;
    const double tau = std::max(0.15, 0.5 * (phases.back().t - phases.front().t));
    double mean = 0.0;
    for (std::size_t i = 0; i < phases.size(); ++i) {
      sample_weight[i] = std::exp(-(anchor - phases[i].t) / tau);
      mean += sample_weight[i];
    }
    if (mean > 1e-9) {
      for (double& value : sample_weight) value *= static_cast<double>(phases.size()) / mean;
    }
  }
  for (int pass = 0; pass < 4; ++pass) {
    double sum_t = 0, sum_phi = 0, sum_tt = 0, sum_tphi = 0, weight = 0;
    for (std::size_t i = 0; i < phases.size(); ++i) {
      if (!keep[i]) continue;
      const double dt = phases[i].t - t0;
      const double w = sample_weight[i];
      sum_t += w * dt;
      sum_phi += w * unwrapped[i];
      sum_tt += w * dt * dt;
      sum_tphi += w * dt * unwrapped[i];
      weight += w;
    }
    if (weight < 6.0) {
      last_reason_ = "too_few_kept";
      return;
    }
    const double denominator = weight * sum_tt - sum_t * sum_t;
    if (!(std::abs(denominator) > 1e-9)) {
      last_reason_ = "degenerate_fit";
      return;
    }
    omega = (weight * sum_tphi - sum_t * sum_phi) / denominator;
    phase0 = (sum_phi - omega * sum_t) / weight;
    if (!std::isfinite(omega) || !std::isfinite(phase0)) {
      last_reason_ = "nonfinite_fit";
      return;
    }
    if (std::abs(omega) < p.min_rate || std::abs(omega) > p.max_rate) {
      last_reason_ = "omega_range"; ROT_DBG("fail omega %.3f\n", omega);
      return;
    }
    double sq = 0;
    double max_abs = 0;
    for (std::size_t i = 0; i < phases.size(); ++i) {
      if (!keep[i]) continue;
      const double residual = wrap_pi(unwrapped[i] - (phase0 + omega * (phases[i].t - t0)));
      sq += residual * residual;
      max_abs = std::max(max_abs, std::abs(residual));
    }
    phase_residual = std::sqrt(sq / weight);
    // 截尾阈值：首轮放宽到 0.35 rad，之后收紧到 max(3*rms, 0.06)。
    // 负结果记录：第二遍截尾门限曾改成 3×1.4826×MAD，离线"估计器有效率"从 39.7%
    // 升到 86.3%，但闭环旋转靶反而从 60%+ 掉到 47/37%（Environment 命中 27/29）——
    // 被 MAD 保留的样本把相位/角速度拟合带偏，"有效率"高但估计是错的。已回退。
    const double threshold = pass == 0 ? 0.35 : std::max(3.0 * phase_residual, 0.06);
    bool changed = false;
    for (std::size_t i = 0; i < phases.size(); ++i) {
      if (!keep[i]) continue;
      const double residual = wrap_pi(unwrapped[i] - (phase0 + omega * (phases[i].t - t0)));
      if (std::abs(residual) > threshold) {
        keep[i] = 0;
        changed = true;
      }
    }
    if (!changed) break;
  }
  // W7 MAD 单轮重拟合（默认关）。旧 W5 的负结果来自"把 MAD 门限当主截尾"，这里
  // 只在既有 4 轮截尾收敛之后，对残差中位数/MAD 仍异常（>4×1.4826×MAD 且 >0.045 rad）
  // 的至多 2 个样本再剔一次，并要求 unweighted RMS 至少下降 12% 才接受；否则原样回退。
  if (p.mad_refit) {
    std::vector<double> residuals;
    residuals.reserve(phases.size());
    for (std::size_t i = 0; i < phases.size(); ++i) {
      if (!keep[i]) continue;
      residuals.push_back(wrap_pi(unwrapped[i] - (phase0 + omega * (phases[i].t - t0))));
    }
    if (residuals.size() >= 8) {
      std::vector<double> sorted = residuals;
      const std::size_t middle = sorted.size() / 2;
      std::nth_element(sorted.begin(), sorted.begin() + middle, sorted.end());
      const double median = sorted[middle];
      std::vector<double> deviations(residuals.size());
      for (std::size_t i = 0; i < residuals.size(); ++i) deviations[i] = std::abs(residuals[i] - median);
      std::nth_element(deviations.begin(), deviations.begin() + middle, deviations.end());
      const double mad = 1.4826 * deviations[middle];
      const double threshold = std::max(4.0 * mad, 0.045);
      std::vector<std::pair<double, std::size_t>> candidates;
      std::size_t row = 0;
      for (std::size_t i = 0; i < phases.size(); ++i) {
        if (!keep[i]) continue;
        if (std::abs(residuals[row] - median) > threshold && row < residuals.size())
          candidates.emplace_back(-std::abs(residuals[row] - median), i);
        ++row;
      }
      if (!candidates.empty()) {
        std::sort(candidates.begin(), candidates.end());
        const std::size_t remove = std::min<std::size_t>(2, candidates.size());
        std::vector<char> trial_keep = keep;
        for (std::size_t k = 0; k < remove; ++k) trial_keep[candidates[k].second] = 0;
        auto fit_with = [&](const std::vector<char>& mask, double* w_out, double* ph_out,
                            double* rms_out) -> bool {
          double sw = 0, st = 0, sphi = 0, stt = 0, stphi = 0;
          for (std::size_t i = 0; i < phases.size(); ++i) {
            if (!mask[i]) continue;
            const double dt = phases[i].t - t0;
            const double w = sample_weight[i];
            sw += w;
            st += w * dt;
            sphi += w * unwrapped[i];
            stt += w * dt * dt;
            stphi += w * dt * unwrapped[i];
          }
          if (!(sw > 6.0)) return false;
          const double denominator = sw * stt - st * st;
          if (!(std::abs(denominator) > 1e-9)) return false;
          const double fit_omega = (sw * stphi - st * sphi) / denominator;
          const double fit_phase0 = (sphi - fit_omega * st) / sw;
          if (!std::isfinite(fit_omega) || !std::isfinite(fit_phase0)) return false;
          double sq = 0.0;
          int count = 0;
          for (std::size_t i = 0; i < phases.size(); ++i) {
            if (!mask[i]) continue;
            const double residual = wrap_pi(unwrapped[i] - (fit_phase0 + fit_omega * (phases[i].t - t0)));
            sq += residual * residual;
            ++count;
          }
          *w_out = fit_omega;
          *ph_out = fit_phase0;
          *rms_out = std::sqrt(sq / std::max(1, count));
          return true;
        };
        double old_rms = 0, new_omega = 0, new_phase0 = 0, new_rms = 0;
        double dummy = 0;
        if (fit_with(keep, &dummy, &dummy, &old_rms) &&
            fit_with(trial_keep, &new_omega, &new_phase0, &new_rms) &&
            std::abs(new_omega) >= p.min_rate && std::abs(new_omega) <= p.max_rate &&
            new_rms < old_rms * 0.88) {
          omega = new_omega;
          phase0 = new_phase0;
          keep = trial_keep;
          phase_residual = new_rms;
          ROT_DBG("mad refit removed %zu rms %.3f -> %.3f\n", remove, old_rms, new_rms);
        }
      }
    }
  }
  int kept = 0;
  for (char flag : keep) kept += flag ? 1 : 0;
  if (kept < 6) {
    last_reason_ = "too_few_kept";
    return;
  }
  // 横向偏移必须真的在动（静止靶只剩 ~1 cm 噪声）且不超过半径（几何约束）。
  // 法线水平方位角跨度（用于拒绝"目标其实没在转"的伪窗口）。用"最大空隙"法算
  // 圆周跨度，避免 ±π 环绕把跨度算成 2π。
  std::vector<double> normal_azimuths;
  for (const auto& sample : used) {
    if (sample.normal.norm() < 0.5) continue;
    normal_azimuths.push_back(std::atan2(sample.normal.y(), sample.normal.x()));
  }
  double normal_azimuth_span = 0.0;
  if (normal_azimuths.size() >= 3) {
    std::sort(normal_azimuths.begin(), normal_azimuths.end());
    double largest_gap = 0.0;
    for (std::size_t i = 0; i < normal_azimuths.size(); ++i) {
      const double next = i + 1 < normal_azimuths.size()
                              ? normal_azimuths[i + 1]
                              : normal_azimuths[0] + 2.0 * kPi;
      largest_gap = std::max(largest_gap, next - normal_azimuths[i]);
    }
    normal_azimuth_span = std::max(0.0, 2.0 * kPi - largest_gap);
  }
  double min_lateral = 1e9, max_lateral = -1e9, max_abs_lateral = 0.0;
  for (std::size_t i = 0; i < phases.size(); ++i) {
    if (!keep[i]) continue;
    const double lateral = phases[i].lateral_offset;
    min_lateral = std::min(min_lateral, lateral);
    max_lateral = std::max(max_lateral, lateral);
    max_abs_lateral = std::max(max_abs_lateral, std::abs(lateral));
  }
  const double lateral_residual = max_lateral - min_lateral;
  if (phase_residual > p.max_phase_residual_rad) {
    last_reason_ = "phase_residual"; ROT_DBG("fail phase_res %.3f\n", phase_residual);
    return;
  }
  if (p.min_normal_azimuth_span_deg > 0.0 &&
      normal_azimuth_span < p.min_normal_azimuth_span_deg * kPi / 180.0) {
    last_reason_ = "normal_span";
    ROT_DBG("fail normal span %.1f deg\n", normal_azimuth_span * 180.0 / kPi);
    return;
  }
  if (lateral_residual < p.min_lateral_span_m) {
    last_reason_ = "lateral_span"; ROT_DBG("fail span %.3f\n", lateral_residual);
    return;
  }
  if (max_abs_lateral > radius * 1.25) {
    last_reason_ = "lateral_amplitude"; ROT_DBG("fail amplitude %.3f\n", max_abs_lateral);
    return;
  }
  // ---- 5) 转轴位置：中心 = 板心 - R*(方向偏移) 的均值；同时给出各槽位高度 ----
  const double anchor_t = samples_.back().t;
  const double anchor_phase0 = phase0 + omega * (anchor_t - t0);
  double phase_anchor = anchor_phase0;
  if (previous && previous->valid) {
    const double predicted = previous->phase + previous->omega * (anchor_t - previous->anchor_t);
    const double branch = std::round((predicted - anchor_phase0) / kHalfPi);
    phase_anchor = anchor_phase0 + branch * kHalfPi;
  }
  // 中心用逐分量中位数（对个别坏 PnP / 伪观测稳健；均值会被 1 个 z 跳变 10 cm 的
  // 观测拖走，直接把俯仰指令带偏）。槽位高度用中位数做差。
  std::vector<double> cx, cy, cz;
  std::array<std::vector<double>, 4> height_values;
  bool slot_used[4] = {false, false, false, false};
  int slots_seen = 0;
  std::vector<int> slot_of(phases.size(), 0);
  for (std::size_t i = 0; i < phases.size(); ++i) {
    if (!keep[i]) continue;
    // 中心估计用"实际板心角"（= asin(横向/半径)，近侧假设），不能用展开后的
    // 虚拟相位：展开相位与真实角相差整数个 pi/2，直接代入会把中心甩出 0.1 m。
    const double actual =
        std::asin(std::clamp(phases[i].lateral_offset / radius, -1.0, 1.0));
    const Eigen::Vector3d offset =
        radius * (-std::cos(actual) * estimate.los + std::sin(actual) * estimate.lateral);
    const Eigen::Vector3d shifted =
        phases[i].position - Eigen::Vector3d(offset.x(), offset.y(), 0.0);
    cx.push_back(shifted.x());
    cy.push_back(shifted.y());
    cz.push_back(shifted.z());
    int slot = static_cast<int>(std::lround((unwrapped[i] - phase_anchor) / kHalfPi));
    slot = ((slot % 4) + 4) % 4;
    slot_of[i] = slot;
    height_values[slot].push_back(phases[i].z);
    if (!slot_used[slot]) {
      slot_used[slot] = true;
      ++slots_seen;
    }
  }
  if (cx.empty() || cy.empty() || cz.empty()) {
    last_reason_ = "no_center";
    return;
  }
  auto median = [](std::vector<double>& values) {
    const std::size_t middle = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + middle, values.end());
    return values[middle];
  };
  Eigen::Vector3d center(median(cx), median(cy), median(cz));
  if (!finite3(center)) {
    last_reason_ = "bad_center";
    return;
  }
  std::array<double, 4> slot_median{{0, 0, 0, 0}};
  for (int slot = 0; slot < 4; ++slot) {
    if (height_values[slot].empty()) continue;
    std::vector<double> values = height_values[slot];
    slot_median[slot] = median(values);
  }
  double mean_seen_height = 0.0;
  int seen_height_count = 0;
  for (int slot = 0; slot < 4; ++slot) {
    if (!slot_used[slot]) continue;
    mean_seen_height += slot_median[slot] - center.z();
    ++seen_height_count;
  }
  if (seen_height_count > 0) mean_seen_height /= seen_height_count;
  for (int slot = 0; slot < 4; ++slot) {
    if (slot_used[slot]) {
      estimate.height[slot] = slot_median[slot] - center.z();
    } else {
      // W7（默认关）：未见过的槽位旧实现给 0；旋转靶 4 块板的高度只差 ~1.4 cm，
      // 用已见槽位均值比 0（= 转轴中心高度）更接近真值，减少换板/选板时的俯仰偏差。
      estimate.height[slot] = p.unseen_slot_height_mean ? mean_seen_height : 0.0;
    }
  }

  // ---- 6) W7 每槽位相位/半径修正（默认关 = 旧行为，env RM_ROTATION_PER_SLOT=1）----
  // 实测 vehicle.glb 四块板的角位置并非严格 90° 等分（相邻间隔 87.8–92.2°），
  // 板心半径也差 0.2024–0.2183 m；统一 R 与严格 π/2 槽位距会带来 ~5–10 mm 的
  // 系统性瞄点偏差。这里用拟合残差反演 4 个槽位的相位偏移（和=0）与半径差（均值=0），
  // 作为 RotationEstimate 的可选修正项，由 slot_center/slot_normal 统一应用。
  if (p.per_slot_correction) {
    std::array<std::vector<double>, 4> phase_residuals;
    std::array<std::vector<double>, 4> radius_residuals;
    for (std::size_t i = 0; i < phases.size(); ++i) {
      if (!keep[i]) continue;
      const int slot = slot_of[i];
      const double phase_res =
          wrap_pi(unwrapped[i] - (phase0 + omega * (phases[i].t - t0)));
      phase_residuals[slot].push_back(phase_res);
      const double sine = std::sin(unwrapped[i]);
      if (std::abs(sine) > 0.3) {
        radius_residuals[slot].push_back(
            (phases[i].lateral_offset - radius * sine) / sine);
      }
    }
    std::array<double, 4> phase_offset{{0, 0, 0, 0}};
    std::array<double, 4> radius_delta{{0, 0, 0, 0}};
    std::array<bool, 4> supported{{false, false, false, false}};
    int supported_count = 0;
    for (int slot = 0; slot < 4; ++slot) {
      if (phase_residuals[slot].size() < 3) continue;
      std::vector<double>& values = phase_residuals[slot];
      const std::size_t middle = values.size() / 2;
      std::nth_element(values.begin(), values.begin() + middle, values.end());
      // 单个槽位可能只覆盖很短的时间段，中位数比均值稳健。
      double offset = values[middle];
      // 4 槽位相位和必须为 0（由下面的零均值化强制）；先做幅度保护。
      offset = std::clamp(offset, -0.06, 0.06);
      phase_offset[slot] = offset;
      if (radius_residuals[slot].size() >= 3) {
        std::vector<double>& radial = radius_residuals[slot];
        const std::size_t rm = radial.size() / 2;
        std::nth_element(radial.begin(), radial.begin() + rm, radial.end());
        radius_delta[slot] = std::clamp(radial[rm], -0.02, 0.02);
      }
      supported[slot] = true;
      ++supported_count;
    }
    if (supported_count >= 2) {
      double mean_phase = 0.0, mean_radius = 0.0;
      for (int slot = 0; slot < 4; ++slot) {
        if (!supported[slot]) continue;
        mean_phase += phase_offset[slot];
        mean_radius += radius_delta[slot];
      }
      mean_phase /= supported_count;
      mean_radius /= supported_count;
      for (int slot = 0; slot < 4; ++slot) {
        if (!supported[slot]) continue;
        phase_offset[slot] -= mean_phase;
        radius_delta[slot] -= mean_radius;
      }
      for (int slot = 0; slot < 4; ++slot) {
        estimate.slot_phase_offset[slot] = phase_offset[slot];
        estimate.slot_radius_delta[slot] = radius_delta[slot];
      }
      estimate.per_slot_valid = true;
    }
  }
  estimate.normal_tilt = p.normal_tilt_correction;

  estimate.valid = true;
  estimate.center = center;
  estimate.radius = radius;
  estimate.omega = omega;
  estimate.phase = phase_anchor;
  estimate.anchor_t = anchor_t;
  estimate.phase_residual = phase_residual;
  estimate.lateral_residual = lateral_residual;
  estimate.samples = kept;
  estimate.slots_seen = slots_seen;
  last_reason_.clear();
  last_slot_ = slot_of.empty() ? 0 : slot_of.back();
  current_ = estimate;
}

std::string RotationEstimator::debug_string() const {
  char buffer[192] = {0};
  if (!current_ || !current_->valid) {
    std::string reason = last_reason_.empty() ? "-" : last_reason_;
    // JSON 日志里不能出现控制字符（换行会把一行 JSON 拆断，后续分析工具只能解析到
    // 第一段）。这里统一替换成空格。
    for (char& c : reason)
      if (static_cast<unsigned char>(c) < 0x20 || c == '"' || c == '\\') c = ' ';
    std::snprintf(buffer, sizeof(buffer), "rot:-/%zu/%s", samples_.size(), reason.c_str());
    return buffer;
  }
  std::snprintf(buffer, sizeof(buffer), "rot:%.2f/%.3f/%d/%zu", current_->omega,
                current_->lateral_residual, current_->slots_seen, samples_.size());
  return buffer;
}

}  // namespace training