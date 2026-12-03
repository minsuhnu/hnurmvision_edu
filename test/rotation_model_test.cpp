// 整车旋转估计的数值测试：合成"小陀螺"观测，覆盖换板、伪板心、静止/平移负样本。
#include "rotation_model.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <stdexcept>

using namespace training;

namespace {
constexpr double kPi = 3.14159265358979323846;

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

struct Truth {
  Eigen::Vector3d center{0.0, -4.5, -0.10};
  double radius = 0.21;
  double omega = 2.0;
  double phase = 0.0;
  std::array<double, 4> height{{-0.004, 0.010, 0.004, 0.010}};

  Eigen::Vector3d center_at(int slot, double t) const {
    const double azimuth = phase + omega * t + slot * kPi / 2.0;
    return {center.x() + radius * std::cos(azimuth), center.y() + radius * std::sin(azimuth),
            center.z() + height[static_cast<std::size_t>(slot)]};
  }
  Eigen::Vector3d normal_at(int slot, double t) const {
    const double azimuth = phase + omega * t + slot * kPi / 2.0;
    return {std::cos(azimuth), std::sin(azimuth), 0.0};
  }
  int facing_slot(double t, const Eigen::Vector3d& origin) const {
    int best = 0;
    double best_face = -2.0;
    for (int slot = 0; slot < 4; ++slot) {
      const Eigen::Vector3d to = center_at(slot, t) - origin;
      const double face = normal_at(slot, t).dot(-to.normalized());
      if (face > best_face) {
        best_face = face;
        best = slot;
      }
    }
    return best;
  }
};

// 只给"正对可见"的板（观测器真实行为）：返回当前正对的槽位。
int visible_slot(const Truth& truth, double t, const Eigen::Vector3d& origin) {
  const int slot = truth.facing_slot(t, origin);
  const Eigen::Vector3d to = truth.center_at(slot, t) - origin;
  const double face = truth.normal_at(slot, t).dot(-to.normalized());
  return face > 0.55 ? slot : -1;
}

void feed_rotation(RotationEstimator& estimator, const Truth& truth, double duration,
                   std::uint32_t seed, double pseudo_fraction, double far_junk_fraction = 0.0) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> position_noise(0.0, 0.004);
  std::normal_distribution<double> normal_noise(0.0, 0.05);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  const Eigen::Vector3d origin(0.0, 0.0, 0.0);
  for (double t = 0.0; t < duration; t += 1.0 / 60.0) {
    const int slot = visible_slot(truth, t, origin);
    if (slot < 0) continue;
    Eigen::Vector3d position = truth.center_at(slot, t);
    Eigen::Vector3d normal = truth.normal_at(slot, t);
    if (uniform(rng) < pseudo_fraction) {
      // 跨板伪配对：板心落在转轴附近、法线仍朝观察者（旧检测器的典型坏观测）。
      position = truth.center + Eigen::Vector3d(position_noise(rng), position_noise(rng), 0.0);
      normal = Eigen::Vector3d(normal_noise(rng), -1.0, 0.0).normalized();
    } else if (uniform(rng) < far_junk_fraction) {
      // 远物错误关联：仿真场地灯具/围挡被配成"装甲板"，PnP 假板心 8–15 m
      //（2026-11-26 旋转靶 aim.jsonl 实测 153/3053 帧，角点仅 ~9 px）。
      position = Eigen::Vector3d(0.8 + 4.0 * uniform(rng), -9.0 - 6.0 * uniform(rng),
                                 0.6 + 2.0 * uniform(rng));
      normal = Eigen::Vector3d(uniform(rng) - 0.5, -1.0, normal_noise(rng)).normalized();
    } else {
      position += Eigen::Vector3d(position_noise(rng), position_noise(rng), position_noise(rng));
      normal += Eigen::Vector3d(normal_noise(rng), normal_noise(rng), 0.0);
      normal.normalize();
    }
    estimator.observe(t, position, normal);
  }
}

// 统计喂入过程中估计器给出 valid 的帧数。
int count_valid_frames(RotationEstimator& estimator, const Truth& truth, double duration,
                       std::uint32_t seed, double far_junk_fraction) {
  // 重喂一遍：count_valid_frames 单独配置估计器，避免调用者重复写循环。
  int valid = 0;
  std::mt19937 rng(seed);
  std::normal_distribution<double> position_noise(0.0, 0.004);
  std::normal_distribution<double> normal_noise(0.0, 0.05);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  const Eigen::Vector3d origin(0.0, 0.0, 0.0);
  for (double t = 0.0; t < duration; t += 1.0 / 60.0) {
    const int slot = visible_slot(truth, t, origin);
    if (slot < 0) continue;
    Eigen::Vector3d position = truth.center_at(slot, t);
    Eigen::Vector3d normal = truth.normal_at(slot, t);
    if (uniform(rng) < far_junk_fraction) {
      position = Eigen::Vector3d(0.8 + 4.0 * uniform(rng), -9.0 - 6.0 * uniform(rng),
                                 0.6 + 2.0 * uniform(rng));
      normal = Eigen::Vector3d(uniform(rng) - 0.5, -1.0, 0.0).normalized();
    } else {
      position += Eigen::Vector3d(position_noise(rng), position_noise(rng), position_noise(rng));
      normal += Eigen::Vector3d(normal_noise(rng), normal_noise(rng), 0.0);
      normal.normalize();
    }
    estimator.observe(t, position, normal);
    const auto estimate = estimator.estimate();
    if (estimate && estimate->valid) ++valid;
  }
  return valid;
}
}  // namespace

int main() {
  try {
    const Truth truth;
    const Eigen::Vector3d origin(0.0, 0.0, 0.0);

    // 1) 干净观测：角速度、相位预测与选板
    {
      RotationParameters parameters;
      parameters.window_s = 1.0;
      RotationEstimator estimator;
      estimator.configure(parameters);
      feed_rotation(estimator, truth, 1.6, 7, 0.0);
      const auto estimate = estimator.estimate();
      check(estimate && estimate->valid, "clean rotation estimate must be valid");
      // 角速度的符号取决于参考系手性与 lateral 方向定义，只校验幅值；方向由
      // 预测位置的一致性检查保证（下面 predicted/actual 的 25 mm 门限）。
      check(std::abs(std::abs(estimate->omega) - truth.omega) < 0.08, "clean rotation omega");
      check(estimate->slots_seen >= 2, "clean rotation sees multiple slots");
      for (double dt : {0.0, 0.08, 0.20}) {
        const double t = estimate->anchor_t + dt;
        const int slot = estimate->best_slot(dt, origin);
        const Eigen::Vector3d predicted = estimate->slot_center(dt, slot);
        const Eigen::Vector3d actual = truth.center_at(truth.facing_slot(t, origin), t);
        check((predicted - actual).norm() < 0.025, "clean rotation predicted plate center");
        // 槽位编号是估计器内部的，与真值编号可以整体错开，因此比较"是否命中真值
        // 最正对那块板的位置"而不是编号；朝向评分须高于 0.8（约 ±37 度以内）。
        check(estimate->facing(dt, slot, origin) > 0.8,
              "clean rotation selects a well-facing plate");
      }
      // 朝向评分：正对板 > 0.9，背向板 < 0
      double facing = 0;
      const int slot = estimate->best_slot(0.0, origin, &facing);
      check(facing > 0.8, "best slot facing score");
      check(estimate->facing(0.0, (slot + 2) % 4, origin) < -0.8, "opposite plate is back-facing");
    }

    // 2) 30% 跨板伪观测：仍然给出正确角速度与预测
    {
      RotationParameters parameters;
      parameters.window_s = 1.0;
      RotationEstimator estimator;
      estimator.configure(parameters);
      feed_rotation(estimator, truth, 1.8, 11, 0.3);
      const auto estimate = estimator.estimate();
      check(estimate && estimate->valid, "estimate survives 30% pseudo observations");
      check(std::abs(std::abs(estimate->omega) - truth.omega) < 0.12, "omega with pseudo observations");
      const int slot = estimate->best_slot(0.2, origin);
      const Eigen::Vector3d predicted = estimate->slot_center(0.2, slot);
      const Eigen::Vector3d actual =
          truth.center_at(truth.facing_slot(estimate->anchor_t + 0.2, origin),
                          estimate->anchor_t + 0.2);
      check((predicted - actual).norm() < 0.035, "prediction with pseudo observations");
    }

    // 3) 静止目标：不能误判成旋转
    {
      RotationEstimator estimator;
      estimator.configure({});
      std::mt19937 rng(3);
      std::normal_distribution<double> noise(0.0, 0.004);
      for (double t = 0.0; t < 1.5; t += 1.0 / 60.0)
        estimator.observe(t, {0.02 + noise(rng), -4.4 + noise(rng), -0.12 + noise(rng)},
                          {0.0, -1.0, 0.0});
      const auto estimate = estimator.estimate();
      check(!estimate || !estimate->valid, "static target must not be reported as rotating");
    }

    // 4) 匀速平移目标：不能误判成旋转
    {
      RotationEstimator estimator;
      estimator.configure({});
      std::mt19937 rng(5);
      std::normal_distribution<double> noise(0.0, 0.004);
      for (double t = 0.0; t < 1.5; t += 1.0 / 60.0) {
        const double across = 0.5 * t;  // 1 m/s 横移
        estimator.observe(t, {across + noise(rng), -4.4, -0.12 + noise(rng)}, {0.0, -1.0, 0.0});
      }
      const auto estimate = estimator.estimate();
      check(!estimate || !estimate->valid, "translating target must not be reported as rotating");
    }

    // 5) 数据不足/时间回退：保持 invalid，不产生跳变
    {
      RotationEstimator estimator;
      estimator.configure({});
      estimator.observe(1.0, {0.0, -4.3, -0.1}, {0.0, -1.0, 0.0});
      estimator.observe(0.5, {0.2, -4.3, -0.1}, {0.0, -1.0, 0.0});
      check(!estimator.estimate() || !estimator.estimate()->valid, "insufficient samples");
    }

    // 6) W5：远物错误关联（8–15 m 假装甲）污染观测流时，距离一致性预筛恢复覆盖率。
    //    2026-11-26 旋转靶 aim.jsonl 实测 153/3053 帧是这类坏关联；旧实现被整窗
    //    phase_residual 拒绝，rotation_used 只有 43–50%。
    {
      RotationParameters clean;
      clean.window_s = 1.2;
      RotationParameters filtered = clean;
      filtered.max_depth_deviation_m = 1.0;
      RotationEstimator baseline;
      baseline.configure(clean);
      RotationEstimator robust;
      robust.configure(filtered);
      const int base_valid = count_valid_frames(baseline, truth, 2.4, 23, 0.15);
      const int robust_valid = count_valid_frames(robust, truth, 2.4, 23, 0.15);
      check(robust_valid > base_valid, "depth gate must recover coverage under far junk");
      const auto estimate = robust.estimate();
      check(estimate && estimate->valid, "robust estimate valid under far junk");
      check(std::abs(std::abs(estimate->omega) - truth.omega) < 0.12,
            "robust omega under far junk");
      const int slot = estimate->best_slot(0.2, origin);
      const Eigen::Vector3d predicted = estimate->slot_center(0.2, slot);
      const double predict_t = estimate->anchor_t + 0.2;
      const Eigen::Vector3d actual =
          truth.center_at(truth.facing_slot(predict_t, origin), predict_t);
      check((predicted - actual).norm() < 0.035, "robust prediction under far junk");
    }

    // 7) W5 负向保护：正弦平移靶（0.5 m 幅度、周期 π = 与考核仿真同参数）在
    //    距离门控 + 圆内预筛 + 越界连续性同时打开时，仍然不能被判成旋转
    //    （历史审计：平移靶误用整车模型命中 0–6%）。
    {
      RotationParameters parameters;
      parameters.window_s = 1.2;
      parameters.max_depth_deviation_m = 1.0;
      parameters.phase_max_lateral_ratio = 1.05;
      parameters.max_lateral_outlier_run = 10;
      RotationEstimator estimator;
      estimator.configure(parameters);
      std::mt19937 rng(17);
      std::normal_distribution<double> noise(0.0, 0.004);
      const double amplitude = 0.5;
      const double period = kPi;  // 峰值速度 2*pi*A/period = 1.0 m/s，与考核仿真一致
      for (double t = 0.0; t < 2.0; t += 1.0 / 60.0) {
        const double across = amplitude * std::sin(2.0 * kPi * t / period);
        estimator.observe(t, {across + noise(rng), -4.4, -0.12 + noise(rng)}, {0.0, -1.0, 0.0});
      }
      const auto estimate = estimator.estimate();
      check(!estimate || !estimate->valid,
            "sinusoid translation must stay invalid with W5 gates");
    }

    // 8) W5：默认参数必须等于旧行为（全部门控关闭、latch 250 ms），保证不开 A/B
    //    开关时现场行为与整改前完全一致、可随时回退。
    {
      RotationParameters parameters;
      check(parameters.max_depth_deviation_m == 0.0, "W5 depth gate off by default");
      check(parameters.phase_max_lateral_ratio == 0.0, "W5 lateral gate off by default");
      check(parameters.max_lateral_outlier_run == 0, "W5 outlier run gate off by default");
      check(std::abs(parameters.latch_s - 0.25) < 1e-12, "W5 latch default 250 ms");
    }

    // 9) W5：早退路径的诊断原因不再空白/粘滞（A/B 归因用）。
    {
      RotationEstimator estimator;
      estimator.configure({});
      estimator.observe(1.0, {0.0, -4.3, -0.1}, {0.0, -1.0, 0.0});
      check(estimator.last_reason() == "few_samples", "diagnostic reason for few samples");
    }

    std::printf("PASS rotation model: omega, phase prediction, slot selection, pseudo outliers, "
                "static/translation rejection, W5 depth gate coverage, W5 translation negative "
                "protection, W5 default-off params\n");
    return 0;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
