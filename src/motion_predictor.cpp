#include "motion_predictor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace training {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kMaxSamples = 400;
// 单次拟合最多使用的样本数（等间隔抽样，保留最新点）：把每帧模型拟合的成本
// 限制在几十微秒量级，避免挤压 60 fps 的实时预算。
constexpr std::size_t kMaxFitSamples = 40;

double wrap_quarter(double angle) { return std::remainder(angle, kPi / 2.0); }

bool finite3(const Eigen::Vector3d& v) { return v.allFinite(); }

struct PolyFit {
  double c0 = 0, c1 = 0, c2 = 0;
  double value(double dt) const { return c0 + c1 * dt + c2 * dt * dt; }
};

bool solve3(const Eigen::Matrix3d& normal, const Eigen::Vector3d& rhs,
            Eigen::Vector3d& solution) {
  if (!normal.allFinite() || !rhs.allFinite()) return false;
  Eigen::LDLT<Eigen::Matrix3d> solver(normal);
  if (solver.info() != Eigen::Success) return false;
  solution = solver.solve(rhs);
  return solution.allFinite();
}

std::optional<PolyFit> fit_polynomial(const std::vector<std::pair<double, double>>& samples,
                                      int order) {
  if (static_cast<int>(samples.size()) < order + 2) return std::nullopt;
  if (order >= 2) {
    Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    for (const auto& sample : samples) {
      const double t = sample.first;
      const Eigen::Vector3d basis(1.0, t, t * t);
      normal += basis * basis.transpose();
      rhs += basis * sample.second;
    }
    Eigen::Vector3d solution;
    if (!solve3(normal, rhs, solution)) return std::nullopt;
    PolyFit fit;
    fit.c0 = solution[0];
    fit.c1 = solution[1];
    fit.c2 = solution[2];
    return fit;
  }
  double n = 0, s1 = 0, s2 = 0, y = 0, sy = 0;
  for (const auto& sample : samples) {
    const double t = sample.first;
    n += 1.0;
    s1 += t;
    s2 += t * t;
    y += sample.second;
    sy += t * sample.second;
  }
  const double determinant = n * s2 - s1 * s1;
  if (!(std::abs(determinant) > 1e-12)) return std::nullopt;
  PolyFit fit;
  fit.c1 = (n * sy - s1 * y) / determinant;
  fit.c0 = (y - fit.c1 * s1) / n;
  fit.c2 = 0.0;
  return fit;
}

// 固定角频率的正弦拟合：value(dt) = mean + a*cos(w dt) + b*sin(w dt)
std::optional<std::array<double, 4>> fit_sine_at(
    const std::vector<std::pair<double, double>>& samples, double omega) {
  if (samples.size() < 6) return std::nullopt;
  Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
  Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
  for (const auto& sample : samples) {
    const Eigen::Vector3d basis(1.0, std::cos(omega * sample.first),
                                std::sin(omega * sample.first));
    normal += basis * basis.transpose();
    rhs += basis * sample.second;
  }
  Eigen::Vector3d solution;
  if (!solve3(normal, rhs, solution)) return std::nullopt;
  return std::array<double, 4>{{omega, solution[0], solution[1], solution[2]}};
}

double sine_cost(const std::vector<std::pair<double, double>>& samples,
                 const std::array<double, 4>& fit) {
  double cost = 0;
  for (const auto& sample : samples) {
    const double model = fit[1] + fit[2] * std::cos(fit[0] * sample.first) +
                         fit[3] * std::sin(fit[0] * sample.first);
    const double residual = sample.second - model;
    cost += residual * residual;
  }
  return cost;
}

// 两段式角频率搜索（粗 0.15 rad/s，细 0.01 rad/s）。
std::optional<double> search_omega(const std::vector<std::pair<double, double>>& samples) {
  if (samples.size() < 8) return std::nullopt;
  double best = 0;
  double best_cost = std::numeric_limits<double>::infinity();
  for (int step = 0; step <= 24; ++step) {
    const double omega = 0.3 + 0.15 * step;
    const auto fit = fit_sine_at(samples, omega);
    if (!fit) continue;
    const double cost = sine_cost(samples, *fit);
    if (cost < best_cost) {
      best_cost = cost;
      best = omega;
    }
  }
  if (!std::isfinite(best_cost)) return std::nullopt;
  const double coarse = best;
  // 粗网格步长 0.15 rad/s，最坏偏差 0.075；细搜索 ±0.08 保证覆盖真实频率。
  for (int step = -8; step <= 8; ++step) {
    const double omega = coarse + 0.01 * step;
    if (omega <= 0.1) continue;
    const auto fit = fit_sine_at(samples, omega);
    if (!fit) continue;
    const double cost = sine_cost(samples, *fit);
    if (cost < best_cost) {
      best_cost = cost;
      best = omega;
    }
  }
  return best;
}

double variance(const std::vector<std::pair<double, double>>& samples) {
  if (samples.size() < 2) return 0;
  double mean = 0;
  for (const auto& sample : samples) mean += sample.second;
  mean /= static_cast<double>(samples.size());
  double sum = 0;
  for (const auto& sample : samples) sum += (sample.second - mean) * (sample.second - mean);
  return sum / static_cast<double>(samples.size());
}

// 等间隔抽稀到 kMaxFitSamples 以内，保留最后一个样本。
std::vector<std::pair<double, double>> thin(const std::vector<std::pair<double, double>>& input) {
  if (input.size() <= kMaxFitSamples) return input;
  std::vector<std::pair<double, double>> output;
  const double stride = static_cast<double>(input.size() - 1) /
                        static_cast<double>(kMaxFitSamples - 1);
  for (std::size_t i = 0; i < kMaxFitSamples - 1; ++i)
    output.push_back(input[static_cast<std::size_t>(std::lround(i * stride))]);
  output.push_back(input.back());
  return output;
}

}  // namespace

const char* motion_kind_name(MotionKind kind) {
  switch (kind) {
    case MotionKind::Linear: return "LINEAR";
    case MotionKind::Quadratic: return "QUADRATIC";
    case MotionKind::Sinusoid: return "SINUSOID";
    case MotionKind::Turret: return "TURRET";
  }
  return "UNKNOWN";
}

int TargetMotion::slot_at(double dt) const {
  if (kind != MotionKind::Turret) return 0;
  double best_face = -2.0;
  int best = 0;
  for (int k = 0; k < 4; ++k) {
    const Eigen::AngleAxisd turn(turn_rate * dt + k * kPi / 2.0, Eigen::Vector3d::UnitZ());
    const double face = -(turn * normal).dot(los);
    if (face > best_face + 1e-9) {
      best_face = face;
      best = k;
    }
  }
  return best;
}

Eigen::Vector3d TargetMotion::position_at(double dt, int forced_slot) const {
  if (!std::isfinite(dt)) return Eigen::Vector3d::Zero();
  double range_estimate = range;
  double lateral_offset = lat;
  double vertical_offset = ver;
  switch (kind) {
    case MotionKind::Linear:
    case MotionKind::Quadratic: {
      range_estimate = range + range_v * dt;
      lateral_offset = lat + lat_v * dt;
      vertical_offset = ver + ver_v * dt;
      if (kind == MotionKind::Quadratic) {
        const double half = 0.5 * dt * dt;
        range_estimate += range_a * half;
        lateral_offset += lat_a * half;
        vertical_offset += ver_a * half;
      }
      break;
    }
    case MotionKind::Sinusoid: {
      const double cosine = std::cos(omega * dt);
      const double sine = std::sin(omega * dt);
      range_estimate = range_mean + range_amp * cosine + range_phase * sine;
      lateral_offset = lat_mean + lat_amp * cosine + lat_phase * sine;
      vertical_offset = ver_mean + ver_amp * cosine + ver_phase * sine;
      break;
    }
    case MotionKind::Turret: {
      // 默认沿用"当前跟踪的那块板"（slot 0，相位锚定在最近一次观测的法线上）：
      // 连续、不会在换板瞬间让瞄点跳 0.3 m。forced_slot>=0 时用于换板一致性检验，
      // 而"最正对板"的选择由 slot_at() 单独提供（日志/调试用）。
      const int slot = forced_slot >= 0 ? forced_slot : 0;
      const Eigen::AngleAxisd turn(turn_rate * dt + slot * kPi / 2.0,
                                   Eigen::Vector3d::UnitZ());
      const Eigen::Vector3d rotated = turn * normal;
      lateral_offset = center_lat + radius * rotated.dot(lateral);
      vertical_offset = ver;
      range_estimate = range + radius * (rotated.dot(los) - normal.dot(los));
      break;
    }
  }
  return los * range_estimate + lateral * lateral_offset + up * vertical_offset;
}

void MotionBank::reset() {
  samples_.clear();
  error_.fill(0.0);
  available_.fill(false);
  selected_ = MotionKind::Linear;
  previous_kind_ = MotionKind::Linear;
  current_.reset();
  previous_.reset();
  frames_ = 0;
}

void MotionBank::observe(const MotionObservation& observation) {
  if (!config_.enabled || !finite3(observation.position)) return;
  MotionObservation sample = observation;
  if (sample.has_normal) {
    const double length = sample.normal.norm();
    if (length > 1e-6 && std::isfinite(length)) {
      sample.normal /= length;
      // 统一为"指向云台一侧"的朝外法线：板面永远朝向观察者，n·p < 0。
      if (sample.normal.dot(sample.position) > 0.0) sample.normal = -sample.normal;
    } else {
      sample.has_normal = false;
    }
  }
  previous_ = current_;
  samples_.push_back(sample);
  while (samples_.size() > kMaxSamples ||
         (!samples_.empty() && sample.t - samples_.front().t > config_.history_s)) {
    samples_.pop_front();
  }
  ++frames_;
  // 验证每两帧做一次即可（EMA 足够），把最贵的正弦/旋转拟合成本减半。
  if (frames_ % 2 == 1 || !current_) validate();
  // 严格按"本帧验证结果"决定是否使用模型：模型被拒绝时立刻回退匀速外推，
  // 不能沿用上一帧的旧模型（实测会让旋转靶在模型失效后仍被旧模型污染 0.5 s 以上）。
  current_ = estimate();
}

std::vector<MotionBank::Point> MotionBank::points(double cutoff, const Frame& frame,
                                                  Eigen::Vector3d* anchor_position,
                                                  double* anchor_time) const {
  std::vector<Point> result;
  if (samples_.empty()) return result;
  const double cutoff_time = samples_.back().t + cutoff;
  std::size_t anchor_index = 0;
  bool found = false;
  for (std::size_t i = 0; i < samples_.size(); ++i) {
    if (samples_[i].t <= cutoff_time + 1e-9) {
      anchor_index = i;
      found = true;
    }
  }
  if (!found) return result;
  const MotionObservation& anchor = samples_[anchor_index];
  if (!finite3(anchor.position)) return result;
  if (anchor_position) *anchor_position = anchor.position;
  if (anchor_time) *anchor_time = anchor.t;
  // 2026-12-05：抽稀必须在"每个模型自己的窗内"做。旧实现先全局等间隔抽稀到
  // kMaxFitSamples（2.6 s 历史 ≈156 样本 → 步长 4 帧 ≈67 ms），再按窗切片；
  // 0.1 s 的匀速窗只剩 2–3 个样本 < 拟合下限 4，Linear 模型因此长期不可用
  // （实测仅 6–21% 帧可用），"高阶模型必须优于匀速 20%"的保守门退化为空门，
  // 二次模型被大量误选。新模式下保留逐帧样本，由 fit() 按窗抽稀
  // （正弦窗 40 点，0.1/0.35 s 短窗保持逐帧密度）。RM_MOTION_PER_WINDOW_THIN=0 回退旧行为。
  static const bool per_window_thin = [] {
    const char* value = std::getenv("RM_MOTION_PER_WINDOW_THIN");
    return value == nullptr || *value == '\0' || std::string(value) != "0";
  }();
  const std::size_t available = anchor_index + 1;
  const std::size_t stride =
      (!per_window_thin && available > kMaxFitSamples)
          ? (available + kMaxFitSamples - 1) / kMaxFitSamples
          : 1;
  for (std::size_t i = 0; i <= anchor_index; i += stride) {
    const auto& sample = samples_[i];
    if (anchor.t - sample.t > config_.history_s) continue;
    Point point;
    point.t = sample.t - anchor.t;
    point.range = sample.position.dot(frame.los);
    point.lat = sample.position.dot(frame.lateral);
    point.ver = sample.position.dot(frame.up);
    point.normal = sample.normal;
    point.has_normal = sample.has_normal;
    if (i > 0) {
      const double jump = (sample.position - samples_[i - 1].position).norm();
      point.discontinuity = jump > config_.switch_gate_m;
      // 更大的跳变（>0.6 m）几乎只能是重捕鬼影/坏关联；真实换板跳变约 0.3 m。
      // fit() 用它做"只取最近连续段"的切分判据，避免平移靶被一次鬼影否决 2.6 s。
      point.big_jump = jump > 0.6;
    }
    result.push_back(point);
  }
  if (!result.empty() && result.back().t < -1e-9) {
    const auto& sample = samples_[anchor_index];
    Point point;
    point.t = 0;
    point.range = sample.position.dot(frame.los);
    point.lat = sample.position.dot(frame.lateral);
    point.ver = sample.position.dot(frame.up);
    point.normal = sample.normal;
    point.has_normal = sample.has_normal;
    result.push_back(point);
  }
  return result;
}

std::optional<TargetMotion> MotionBank::fit(MotionKind kind, double cutoff) const {
  if (samples_.empty()) return std::nullopt;
  if (kind == MotionKind::Turret && !config_.turret_enabled) return std::nullopt;
  const double cutoff_time = samples_.back().t + cutoff;
  std::optional<Eigen::Vector3d> anchor_position;
  for (const auto& sample : samples_) {
    if (sample.t <= cutoff_time + 1e-9 && finite3(sample.position))
      anchor_position = sample.position;
  }
  if (!anchor_position) return std::nullopt;
  Frame frame;
  const double length = anchor_position->norm();
  if (length > 1e-6) {
    frame.los = anchor_position->normalized();
    Eigen::Vector3d up =
        Eigen::Vector3d::UnitZ() - Eigen::Vector3d::UnitZ().dot(frame.los) * frame.los;
    if (up.norm() < 1e-3) {
      // 目标几乎在正上方/正下方：改用世界 +y 构造正交基。
      up = Eigen::Vector3d::UnitY() - Eigen::Vector3d::UnitY().dot(frame.los) * frame.los;
      if (up.norm() < 1e-6) up = Eigen::Vector3d::UnitX();
    }
    frame.up = up.normalized();
    frame.lateral = frame.up.cross(frame.los).normalized();
  }
  double anchor_time = 0;
  Eigen::Vector3d anchor_world;
  const std::vector<Point> all = points(cutoff, frame, &anchor_world, &anchor_time);
  if (all.size() < 4) return std::nullopt;

  TargetMotion motion;
  motion.valid = true;
  motion.kind = kind;
  motion.los = frame.los;
  motion.lateral = frame.lateral;
  motion.up = frame.up;
  motion.range = all.back().range;
  motion.lat = all.back().lat;
  motion.ver = all.back().ver;

  const double window = [&] {
    switch (kind) {
      case MotionKind::Linear: return config_.linear_window_s;
      case MotionKind::Quadratic: return config_.quadratic_window_s;
      case MotionKind::Sinusoid: return config_.sinusoid_window_s;
      case MotionKind::Turret: return config_.turret_window_s;
    }
    return config_.linear_window_s;
  }();
  std::vector<std::pair<double, double>> range_samples;
  std::vector<std::pair<double, double>> lateral_samples;
  std::vector<std::pair<double, double>> vertical_samples;
  std::vector<Point> turret_samples;
  // 2026-12-05：单个坏观测/重捕鬼影不再否决整个 2.6 s 窗。对二次/正弦只把
  // "大跳变"（>0.6 m；真实换板约 0.3 m）当作分段点：丢弃更早样本，从跳变之后
  // 重新起一段。旧模式（RM_MOTION_SEGMENT_FIT=0）或小跳变保持"整窗拒绝"，
  // 以保住旋转靶上"所有模型都被拒绝、回退匀速"的既有行为。
  static const bool segment_fit = [] {
    const char* value = std::getenv("RM_MOTION_SEGMENT_FIT");
    return value == nullptr || *value == '\0' || std::string(value) != "0";
  }();
  for (const auto& point : all) {
    if (point.t < -window) continue;
    if (point.discontinuity && (kind == MotionKind::Quadratic || kind == MotionKind::Sinusoid)) {
      if (!segment_fit || !point.big_jump) return std::nullopt;
      range_samples.clear();
      lateral_samples.clear();
      vertical_samples.clear();
      turret_samples.clear();
      // 跳变后的第一帧本身就是鬼影/坏关联的概率很高，跳过它、从下一帧重新累计。
      continue;
    }
    range_samples.emplace_back(point.t, point.range);
    lateral_samples.emplace_back(point.t, point.lat);
    vertical_samples.emplace_back(point.t, point.ver);
    if (point.has_normal) turret_samples.push_back(point);
  }
  if (lateral_samples.size() < 4) return std::nullopt;
  // 按窗抽稀：正弦 2.6 s 窗最多 40 点；0.1/0.35 s 短窗样本少，thin 为恒等。
  range_samples = thin(range_samples);
  lateral_samples = thin(lateral_samples);
  vertical_samples = thin(vertical_samples);

  switch (kind) {
    case MotionKind::Linear:
    case MotionKind::Quadratic: {
      const int order = kind == MotionKind::Linear ? 1 : 2;
      const auto range_fit = fit_polynomial(range_samples, order);
      const auto lateral_fit = fit_polynomial(lateral_samples, order);
      const auto vertical_fit = fit_polynomial(vertical_samples, order);
      if (!range_fit || !lateral_fit || !vertical_fit) return std::nullopt;
      motion.range = range_fit->c0;
      motion.range_v = range_fit->c1;
      motion.range_a = range_fit->c2;
      motion.lat = lateral_fit->c0;
      motion.lat_v = lateral_fit->c1;
      motion.lat_a = lateral_fit->c2;
      motion.ver = vertical_fit->c0;
      motion.ver_v = vertical_fit->c1;
      motion.ver_a = vertical_fit->c2;
      return motion;
    }
    case MotionKind::Sinusoid: {
      const double range_var = variance(range_samples);
      const double lateral_var = variance(lateral_samples);
      const double vertical_var = variance(vertical_samples);
      const auto* driver = &lateral_samples;
      double best_var = lateral_var;
      if (range_var > best_var) { driver = &range_samples; best_var = range_var; }
      if (vertical_var > best_var) { driver = &vertical_samples; best_var = vertical_var; }
      const auto omega = search_omega(*driver);
      if (!omega || !std::isfinite(*omega) || std::abs(*omega) < 0.5 ||
          std::abs(*omega) > 6.0)
        return std::nullopt;
      const auto range_fit = fit_sine_at(range_samples, *omega);
      const auto lateral_fit = fit_sine_at(lateral_samples, *omega);
      const auto vertical_fit = fit_sine_at(vertical_samples, *omega);
      if (!range_fit || !lateral_fit || !vertical_fit) return std::nullopt;
      motion.omega = *omega;
      motion.range_mean = (*range_fit)[1];
      motion.range_amp = (*range_fit)[2];
      motion.range_phase = (*range_fit)[3];
      motion.lat_mean = (*lateral_fit)[1];
      motion.lat_amp = (*lateral_fit)[2];
      motion.lat_phase = (*lateral_fit)[3];
      motion.ver_mean = (*vertical_fit)[1];
      motion.ver_amp = (*vertical_fit)[2];
      motion.ver_phase = (*vertical_fit)[3];
      // 合理性上限：教学/考核场景的振幅都在米级以内。短弧上拟合出的巨大振幅
      // 一旦外推会把指令甩出几十度（实测 0.64 rad 的跳变直接丢目标）。
      const double amplitude = std::hypot(motion.lat_amp, motion.lat_phase);
      if (!(amplitude <= 1.5) || !std::isfinite(amplitude)) return std::nullopt;
      if (!(std::abs(motion.range_amp) <= 1.5) || !(std::abs(motion.range_phase) <= 1.5))
        return std::nullopt;
      if (!(std::abs(motion.ver_amp) <= 1.0) || !(std::abs(motion.ver_phase) <= 1.0))
        return std::nullopt;
      return motion;
    }
    case MotionKind::Turret: {
      // 板法线方位角（法线指向云台一侧），相邻槽位相差 90 度，用 mod 90 度折叠。
      if (turret_samples.size() < 10) return std::nullopt;
      // 板法线方位角是"每帧噪声 10–20 度"的方向量，且换板时跳 90 度。
      // 先用相邻帧折叠差分的中位数得到粗角速度，再用它把整段方位角展开成连续
      // 序列，最后做一次最小二乘斜率 —— 比直接在长窗上做 mod 90 度拟合稳得多
      // （长窗会因折叠产生 aliasing，实测会把 2 rad/s 估成 0.7）。
      std::vector<double> rates;
      rates.reserve(turret_samples.size());
      for (std::size_t i = 1; i < turret_samples.size(); ++i) {
        const double dt = turret_samples[i].t - turret_samples[i - 1].t;
        if (!(std::abs(dt) > 1e-5)) continue;
        const double a0 = std::atan2(turret_samples[i - 1].normal.y(),
                                     turret_samples[i - 1].normal.x());
        const double a1 = std::atan2(turret_samples[i].normal.y(),
                                    turret_samples[i].normal.x());
        const double rate = wrap_quarter(a1 - a0) / dt;
        if (std::isfinite(rate) && std::abs(rate) < 12.0) rates.push_back(rate);
      }
      if (rates.size() < 6) return std::nullopt;
      std::nth_element(rates.begin(), rates.begin() + rates.size() / 2, rates.end());
      const double coarse_rate = rates[rates.size() / 2];
      if (!std::isfinite(coarse_rate)) return std::nullopt;
      const double newest_azimuth = std::atan2(turret_samples.back().normal.y(),
                                               turret_samples.back().normal.x());
      // 用粗角速度把方位角展开成连续序列（mod 90 度折叠到最接近的槽位分支），
      // 再对 (dt, 展开角) 做最小二乘，得到不受 aliasing 影响的角速度。
      double sum_t = 0, sum_az = 0, sum_tt = 0, sum_taz = 0;
      for (const auto& point : turret_samples) {
        const double dt = point.t;
        const double azimuth = std::atan2(point.normal.y(), point.normal.x());
        const double value =
            newest_azimuth + coarse_rate * dt +
            std::remainder(azimuth - newest_azimuth - coarse_rate * dt, kPi / 2.0);
        sum_t += dt;
        sum_az += value;
        sum_tt += dt * dt;
        sum_taz += dt * value;
      }
      const double count = static_cast<double>(turret_samples.size());
      const double denominator_rate = count * sum_tt - sum_t * sum_t;
      if (!(std::abs(denominator_rate) > 1e-9)) return std::nullopt;
      double best_rate = (count * sum_taz - sum_t * sum_az) / denominator_rate;
      if (!std::isfinite(best_rate) || std::abs(best_rate) < config_.turret_min_rate)
        best_rate = coarse_rate;
      if (std::abs(best_rate) < config_.turret_min_rate) return std::nullopt;

      // 板心 = 转轴 + radius*(朝外法线)：对 lat 做关于 (normal·lateral) 的线性回归。
      double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, vertical_sum = 0;
      for (const auto& point : turret_samples) {
        const double x = point.normal.dot(frame.lateral);
        const double y = point.lat;
        n += 1.0;
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        vertical_sum += point.ver;
      }
      const double denominator = n * sxx - sx * sx;
      if (n < 10 || !(std::abs(denominator) > 1e-9)) return std::nullopt;
      const double radius = (n * sxy - sx * sy) / denominator;
      const double center = (sy - radius * sx) / n;
      if (!std::isfinite(radius) || !std::isfinite(center)) return std::nullopt;
      if (radius < config_.turret_min_radius || radius > config_.turret_max_radius)
        return std::nullopt;
      motion.normal = turret_samples.back().normal;
      motion.radius = radius;
      motion.center_lat = center;
      motion.turn_rate = best_rate;
      motion.ver = vertical_sum / n;
      motion.lat = center + radius * motion.normal.dot(frame.lateral);
      motion.slot = motion.slot_at(0.0);
      return motion;
    }
  }
  return std::nullopt;
}

void MotionBank::validate() {
  if (samples_.size() < 8 || !config_.enabled) return;
  const double horizon = config_.validation_horizon_s;
  const MotionObservation& newest = samples_.back();
  const std::array<MotionKind, 4> kinds{{MotionKind::Linear, MotionKind::Quadratic,
                                        MotionKind::Sinusoid, MotionKind::Turret}};
  const Eigen::Vector3d direction = newest.position.norm() > 1e-6
                                        ? newest.position.normalized()
                                        : Eigen::Vector3d(1, 0, 0);
  Eigen::Vector3d up =
      Eigen::Vector3d::UnitZ() - Eigen::Vector3d::UnitZ().dot(direction) * direction;
  if (up.norm() < 1e-3)
    up = Eigen::Vector3d::UnitY() - Eigen::Vector3d::UnitY().dot(direction) * direction;
  up.normalize();
  const Eigen::Vector3d lateral = up.cross(direction).normalized();
  // 换板带来的位置跳变对"非旋转模型"是观测噪声，不应当计入验证误差（否则旋转靶
  // 上所有模型误差都被抬到 0.3 m，模型选择失效）。
  const double jump = samples_.size() >= 2
                          ? (newest.position - samples_[samples_.size() - 2].position).norm()
                          : 0.0;
  const bool switched = jump > config_.switch_gate_m;
  for (std::size_t index = 0; index < kinds.size(); ++index) {
    const auto model = fit(kinds[index], -horizon);
    if (!model) {
      available_[index] = false;
      continue;
    }
    double error = std::numeric_limits<double>::infinity();
    if (kinds[index] == MotionKind::Turret) {
      // 旋转模型用"最近槽位"误差：观测到哪块板都能解释，衡量的是相位是否准确。
      const Eigen::Vector3d predicted_at = model->position_at(horizon);
      for (int slot = -1; slot < 4; ++slot) {
        const Eigen::Vector3d predicted = model->position_at(horizon, slot);
        if (!finite3(predicted)) continue;
        const double candidate = (predicted - newest.position).norm();
        if (candidate < error) error = candidate;
      }
      (void)predicted_at;
    } else {
      if (switched) continue;
      const Eigen::Vector3d predicted = model->position_at(horizon);
      if (!finite3(predicted)) {
        available_[index] = false;
        continue;
      }
      const Eigen::Vector3d delta = predicted - newest.position;
      error = std::hypot(delta.dot(lateral), delta.dot(up));
    }
    if (!std::isfinite(error)) continue;
    if (!available_[index]) {
      error_[index] = error;
      available_[index] = true;
    } else {
      error_[index] += 0.35 * (error - error_[index]);
    }
  }
}

double MotionBank::validation_error(MotionKind kind) const {
  const auto index = static_cast<std::size_t>(kind);
  if (index >= error_.size() || !available_[index]) return -1.0;
  return error_[index];
}

std::string MotionBank::debug_string() const {
  std::string text;
  const std::array<MotionKind, 4> kinds{{MotionKind::Linear, MotionKind::Quadratic,
                                        MotionKind::Sinusoid, MotionKind::Turret}};
  char buffer[64];
  for (const auto kind : kinds) {
    const auto index = static_cast<std::size_t>(kind);
    if (!available_[index]) {
      text += "-";
    } else {
      std::snprintf(buffer, sizeof(buffer), "%.3f", error_[index]);
      text += buffer;
    }
    text += (kind == MotionKind::Turret) ? "" : "/";
  }
  return text;
}

std::optional<TargetMotion> MotionBank::estimate() {
  if (!config_.enabled || samples_.size() < 4) return std::nullopt;
  const std::array<MotionKind, 4> kinds{{MotionKind::Linear, MotionKind::Quadratic,
                                        MotionKind::Sinusoid, MotionKind::Turret}};
  // 选择规则（关键）：
  //   1) 只在"高阶模型（二次/正弦）明显优于匀速"时偏离旧实现；
  //   2) 并且验证误差本身足够小（max_error_m），否则该模型不可信；
  //   3) 切换还要求相对改进 20%，避免两模型误差接近时逐帧来回切换造成瞄点抖动。
  // 实测意义：正弦靶（平移）验证误差 ~1 cm、比匀速好 4 倍 → 采用；旋转靶所有
  // 模型误差都在 15 cm 量级（换板锯齿）→ 全部拒绝，回退匀速，与旧基线等价。
  const std::array<double, 4> penalty{{0.0, 0.002, 0.004, 0.006}};
  const double linear_error =
      available_[0] ? error_[0] : std::numeric_limits<double>::infinity();
  int best_index = -1;
  double best_score = std::numeric_limits<double>::infinity();
  for (std::size_t index = 1; index < kinds.size(); ++index) {
    if (!available_[index]) continue;
    if (!(error_[index] <= config_.max_error_m)) continue;
    if (!(error_[index] < config_.linear_improvement * linear_error)) continue;
    const double score = error_[index] + penalty[index];
    if (score < best_score) {
      best_score = score;
      best_index = static_cast<int>(index);
    }
  }
  // 注意：曾把"保持已选模型"的阈值放宽到 1.6×max_error 并去掉 0.8 相对改进要求，
  // 平移靶 4 次尝试均值反而从 69.0% 掉到 66.2%（模型在"可用/不可用"边界附近
  // 的抖动被压住，但更容易长期停在拟合不好的模型上），已回退。
  const auto current_index = static_cast<std::size_t>(previous_kind_);
  if (current_index > 0 && current_index < kinds.size() && available_[current_index] &&
      error_[current_index] <= config_.max_error_m &&
      error_[current_index] < config_.linear_improvement * linear_error) {
    const double current_score = error_[current_index] + penalty[current_index];
    if (!(best_score < 0.8 * current_score)) best_index = static_cast<int>(current_index);
  }
  if (best_index <= 0) return std::nullopt;  // 回退匀速外推（旧实现）
  auto model = fit(kinds[static_cast<std::size_t>(best_index)], 0.0);
  if (!model) return std::nullopt;
  // 一致性护栏：0.2 s 预测必须落在"当前观测附近"的合理包络内，否则宁可回退
  // 简单模型。外推异常是丢目标的高危失败模式（一次 0.6 rad 的跳变就会让云台
  // 甩出视野且再也回不来）。
  {
    const Eigen::Vector3d predicted = model->position_at(0.20);
    const Eigen::Vector3d observed = samples_.back().position;
    if (!predicted.allFinite() || (predicted - observed).norm() > 1.0) {
      auto fallback = fit(MotionKind::Linear, 0.0);
      if (!fallback) return std::nullopt;
      model = fallback;
    }
  }
  selected_ = model->kind;
  previous_kind_ = model->kind;
  model->confidence = 1.0 / (1.0 + 4.0 * error_[static_cast<std::size_t>(best_index)]);
  return model;
}

}  // namespace training