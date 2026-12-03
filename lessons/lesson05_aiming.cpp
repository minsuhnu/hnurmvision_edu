#include "lessons.hpp"
#include "ballistics.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <limits>

namespace training {
BallisticSolution solve_ballistic(double speed_mps, double horizontal_m, double height_m) {
  if (!std::isfinite(speed_mps) || speed_mps <= 0 || !std::isfinite(horizontal_m) ||
      horizontal_m < 1e-6 || !std::isfinite(height_m)) return {};
  constexpr double gravity = 9.81;
  const double ratio = horizontal_m / speed_mps;
  const double a = gravity * ratio * ratio / 2;
  const double disc = horizontal_m * horizontal_m - 4 * a * (a + height_m);
  const double tolerance = 32 * std::numeric_limits<double>::epsilon() *
                           (horizontal_m * horizontal_m + std::abs(4 * a * (a + height_m)));
  if (!std::isfinite(a) || a <= 0 || !std::isfinite(disc) || disc < -tolerance) return {};
  const double root = std::sqrt(std::max(0.0, disc));
  // 有理化低伸解，避免近距离时两个相近数相减丢失精度。
  const double theta = std::atan(2 * (a + height_m) / (horizontal_m + root));
  const double flight = horizontal_m / (speed_mps * std::cos(theta));
  if (!std::isfinite(flight) || flight <= 0) return {};
  return {theta, flight, true};
}

BallisticSolution solve_ballistic_drag(double speed_mps, double horizontal_m, double height_m,
                                       double drag_coefficient, double mass_kg,
                                       double diameter_m) {
  if (drag_coefficient <= 0.0) return solve_ballistic(speed_mps, horizontal_m, height_m);
  if (!std::isfinite(speed_mps) || speed_mps <= 0 || !std::isfinite(horizontal_m) ||
      horizontal_m < 1e-6 || !std::isfinite(height_m) || !std::isfinite(drag_coefficient) ||
      !std::isfinite(mass_kg) || mass_kg <= 0 || !std::isfinite(diameter_m) || diameter_m <= 0)
    return {};
  constexpr double gravity = 9.81;
  constexpr double air_density = 1.225;
  const double area = kPi * diameter_m * diameter_m / 4.0;
  const double drag_k = 0.5 * air_density * drag_coefficient * area / mass_kg;
  const double dt = 1e-3;
  auto height_at = [&](double theta, double* flight_out, bool* ok) -> double {
    double x = 0, z = 0;
    double vx = speed_mps * std::cos(theta);
    double vz = speed_mps * std::sin(theta);
    double t = 0;
    *ok = false;
    for (int step = 0; step < 4000 && t < 3.0; ++step) {
      const double speed = std::hypot(vx, vz);
      const double ax = -drag_k * speed * vx;
      const double az = -gravity - drag_k * speed * vz;
      // RK4 for (x,z,vx,vz).
      const double vx2 = vx + 0.5 * dt * ax, vz2 = vz + 0.5 * dt * az;
      const double s2 = std::hypot(vx2, vz2);
      const double ax2 = -drag_k * s2 * vx2, az2 = -gravity - drag_k * s2 * vz2;
      const double vx3 = vx + 0.5 * dt * ax2, vz3 = vz + 0.5 * dt * az2;
      const double s3 = std::hypot(vx3, vz3);
      const double ax3 = -drag_k * s3 * vx3, az3 = -gravity - drag_k * s3 * vz3;
      const double vx4 = vx + dt * ax3, vz4 = vz + dt * az3;
      const double s4 = std::hypot(vx4, vz4);
      const double ax4 = -drag_k * s4 * vx4, az4 = -gravity - drag_k * s4 * vz4;
      const double nx = x + dt * (vx + 2 * vx2 + 2 * vx3 + vx4) / 6.0;
      const double nz = z + dt * (vz + 2 * vz2 + 2 * vz3 + vz4) / 6.0;
      const double nvx = vx + dt * (ax + 2 * ax2 + 2 * ax3 + ax4) / 6.0;
      const double nvz = vz + dt * (az + 2 * az2 + 2 * az3 + az4) / 6.0;
      if (nx >= horizontal_m) {
        const double fraction = (horizontal_m - x) / std::max(1e-9, nx - x);
        *flight_out = t + fraction * dt;
        *ok = true;
        return z + fraction * (nz - z);
      }
      x = nx; z = nz; vx = nvx; vz = nvz; t += dt;
      if (z < -5.0) break;
    }
    return z;
  };
  const double low = -0.35, high = kPi / 4.0;
  double previous_angle = low, previous_error = 0;
  bool have_previous = false;
  for (int i = 0; i <= 80; ++i) {
    const double theta = low + (high - low) * i / 80.0;
    double flight = 0;
    bool ok = false;
    const double error = height_at(theta, &flight, &ok) - height_m;
    if (ok && have_previous && previous_error <= 0 && error >= 0) {
      double a = previous_angle, b = theta;
      for (int iter = 0; iter < 40; ++iter) {
        const double mid = 0.5 * (a + b);
        double f = 0;
        bool fok = false;
        const double e = height_at(mid, &f, &fok) - height_m;
        if (!fok) break;
        if (e < 0) a = mid; else b = mid;
      }
      const double theta_solution = 0.5 * (a + b);
      double flight_solution = 0;
      bool solved = false;
      height_at(theta_solution, &flight_solution, &solved);
      if (solved && std::isfinite(flight_solution) && flight_solution > 0)
        return {theta_solution, flight_solution, true};
    }
    previous_angle = theta;
    previous_error = error;
    have_previous = ok;
  }
  return {};
}

// 第五讲：弹道解算
//
// 输入格式：
//   target       : const Target&；position 单位 m，velocity 单位 m/s，二者均采用
//                  第四讲规定的 x 向前、y 向左、z 向上坐标系。
//   timestamp    : TimePoint，target 对应的图像时刻，用于计算预测时间。
//   bullet_speed : double，弹丸初速度，单位 m/s，必须为有限正数。
// 输出格式：
//   Command：
//   - control : true 表示请求云台跟随；无法产生安全解时必须为 false；
//   - shoot   : true 表示请求发射，最终仍受 IO 层 allow_fire 和有效性门控；
//   - yaw     : 世界/IMU 参考系下的绝对偏航角，单位 rad；
//   - pitch   : 世界/IMU 参考系下的绝对俯仰角，单位 rad。
// 验收：仿真器完成静止靶、平移靶任务。
Command lesson05_aiming(const Target& target, TimePoint timestamp, double bullet_speed,
                        double extra_lead_s, double vertical_bias_m, double lead_bias_s) {
  Command command;
  const double image_age = std::chrono::duration<double>(Clock::now() - timestamp).count();
  const double lead_bias = std::isfinite(lead_bias_s) ? lead_bias_s : 0.0;
  const double lead = std::isfinite(extra_lead_s) && extra_lead_s > 0 && extra_lead_s <= 0.2
                          ? extra_lead_s : 0.0;
  const double dt = std::max(0.0, image_age + lead + lead_bias);
  // 注意：fail-closed 的判据用**原始图像年龄**，而不是加偏置后的 dt——偏置允许
  // 把 dt 压到 0（提前量矫正），但"时间戳在未来"仍然必须拒绝（旧行为）。
  if (timestamp == TimePoint{} || !std::isfinite(image_age) || image_age < -0.005 ||
      !std::isfinite(dt) || dt > 0.5 ||
      !std::isfinite(bullet_speed) || bullet_speed <= 0 ||
      !target.position.allFinite() || !target.velocity.allFinite())
    return command;

  const double vertical_bias =
      std::isfinite(vertical_bias_m) && std::abs(vertical_bias_m) <= 0.3 ? vertical_bias_m : 0.0;
  const double now_seconds =
      std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
  // 旋转提前量模式（env 开关，默认 legacy = 旧行为，可随时回退）：
  //   RM_ROT_ANCHOR_MODE=obs：整车旋转模型的状态锚定在"最后一次观测的成像时刻"，
  //     从 anchor 到命中时刻的真实时长 = (now-anchor) + 链路提前量 + 弹道飞行；
  //     旧实现此处在 (now-anchor) 之外又加了一次 impact_lead（其中已含 image_age），
  //     等价于把图像年龄算了两次（实测 image_age p50 55 ms → 相位多转 0.11 rad，
  //     板心切向偏 2.3 cm）。默认关，用于 A/B 与现场回退。
  //   RM_ROT_LEAD_MS=<ms>：旋转项专属额外提前量（正=多给），用于精细标定。
  // 默认采用 obs 锚定 + 25 ms 精细标定（A/B：板心切向偏差 -1.46 cm → +0.25 cm，
  // abs p50 2.14 → 1.58 cm，control +0.7 pt）。RM_ROT_ANCHOR_MODE=legacy 回退旧行为；
  // RM_ROT_LEAD_MS 覆盖额外提前量。
  static const bool rotation_anchor_obs = [] {
    const char* value = std::getenv("RM_ROT_ANCHOR_MODE");
    return value == nullptr || std::string(value) != "legacy";
  }();
  static const double rotation_lead_extra_s = [] {
    const char* value = std::getenv("RM_ROT_LEAD_MS");
    return value ? std::stod(value) / 1000.0 : 0.025;
  }();
  double impact_facing = 1.0;
  double flight = 0;
  for (int i = 0; i < 30; ++i) {
    // 命中时刻的板心位置：优先用运动模型库产出的模型（匀速/二次/正弦/整车旋转），
    // 模型不可用时回退匀速外推，与旧实现行为一致。
    const double impact_lead = dt + flight;
    const Eigen::Vector3d linear_hit = target.position + target.velocity * impact_lead;
    Eigen::Vector3d hit = linear_hit;
    if (target.rotation.valid) {
      // 整车旋转：命中时刻 = 观测时刻 + 图像年龄 + 链路提前量 + 弹道飞行时间。
      // 直接预测四块板的位置/朝向，选最正对枪口的一块（带迟滞，避免两块板交替
      // 最正对时瞄点每帧来回跳 0.3 m）。这是旋转靶的核心预测路径。
      const double from_anchor =
          now_seconds - target.rotation.anchor_t +
          (rotation_anchor_obs ? (lead + lead_bias + flight) : impact_lead) +
          rotation_lead_extra_s;
      double facing_best = -2.0;
      const int best_slot = target.rotation.best_slot(from_anchor, Eigen::Vector3d::Zero(), &facing_best);
      int slot = best_slot;
      double facing = facing_best;
      if (target.preferred_slot >= 0) {
        const double preferred =
            target.rotation.facing(from_anchor, target.preferred_slot, Eigen::Vector3d::Zero());
        if (preferred > facing_best - 0.10) {
          slot = target.preferred_slot;
          facing = preferred;
        }
      }
      const Eigen::Vector3d model_hit = target.rotation.slot_center(from_anchor, slot);
      if (model_hit.allFinite()) {
        hit = model_hit;
        impact_facing = facing;
      }
    } else if (target.motion.valid) {
      const Eigen::Vector3d model_hit = target.motion.position_at(impact_lead);
      // 模型只允许在匀速预测附近做有界修正（<=0.8 m）。异常外推时回退匀速，
      // 保证任何模型故障都不会把云台甩出目标视野。
      if (model_hit.allFinite() && (model_hit - linear_hit).norm() <= 0.8) hit = model_hit;
    }
    // 横向正弦预测只覆盖 x（yaw）分量：旋转靶换板后 y/z 可能仍有锯齿，
    // 但 x 的周期运动是可拟合的；偏离线性预测 >0.6 m 时拒绝。
    if (!target.rotation.valid && target.lateral_valid && std::isfinite(impact_lead) &&
        impact_lead >= 0 && impact_lead <= 0.5) {
      const double lateral = target.lateral_a * std::sin(target.lateral_omega * impact_lead) +
                             target.lateral_b * std::cos(target.lateral_omega * impact_lead) +
                             target.lateral_c;
      if (std::isfinite(lateral) && std::abs(lateral - linear_hit.x()) <= 0.6)
        hit.x() = lateral;
    }
    // 距离用平滑值：单目 PnP 的距离抖动（旋转靶实测 3.6–5.4 m）会让弹道解算的
    // 抬枪角逐帧跳变，既伤命中率又让"云台到位"门控大量误杀。方向（yaw）在水平
    // 等比缩放后不变，只有距离/下坠补偿使用平滑值。
    if (!target.rotation.valid && target.range_smoothed > 0 && hit.allFinite()) {
      const double horizontal = std::hypot(hit.x(), hit.y());
      if (horizontal > 1e-6) {
        const double scale = target.range_smoothed / horizontal;
        if (std::isfinite(scale) && scale > 0.5 && scale < 2.0) {
          hit.x() *= scale;
          hit.y() *= scale;
        }
      }
    }
    // 板心高度用 EMA 值（静止/平移靶高度基本不变，原始 PnP 竖直抖动 ±5 cm 会把
    // 俯仰指令抖到开火门控之外）。旋转靶由整车模型给四槽位高度，不走这里。
    if (!target.rotation.valid && std::abs(target.height_smoothed) > 1e-6) {
      hit.z() = target.height_smoothed + target.velocity.z() * impact_lead;
    }
    // 竖直偏置：把解算目标下压到真实板心（单目观测中心系统性偏高 41 mm）。
    hit.z() -= vertical_bias;
    const double d = std::hypot(hit.x(), hit.y());
    if (!hit.allFinite() || !std::isfinite(d) || d < 1e-6)
      return {};
    static const bool drag_enabled = [] {
      const char* value = std::getenv("RM_BALLISTIC_DRAG");
      return value && std::string(value) != "0";
    }();
    static const double drag_cd = [] {
      const char* value = std::getenv("RM_BULLET_CD");
      return value ? std::stod(value) : 0.47;
    }();
    static const double drag_mass = [] {
      const char* value = std::getenv("RM_BULLET_MASS_KG");
      return value ? std::stod(value) : 0.0032;
    }();
    static const double drag_diameter = [] {
      const char* value = std::getenv("RM_BULLET_DIAMETER_M");
      return value ? std::stod(value) : 0.017;
    }();
    const auto ballistic = drag_enabled
                               ? solve_ballistic_drag(bullet_speed, d, hit.z(), drag_cd,
                                                      drag_mass, drag_diameter)
                               : solve_ballistic(bullet_speed, d, hit.z());
    if (!ballistic.solvable) return {};
    if (std::abs(ballistic.flight_time - flight) < 0.001) {
      const double distance = hit.norm();
      if (!std::isfinite(distance)) return {};
      command.control = true;
      command.yaw = std::atan2(hit.y(), hit.x());
      command.pitch = 25 * kPi / 180 - ballistic.theta;
      command.target_distance = distance;
      command.impact_facing = target.rotation.valid ? impact_facing : 1.0;
      command.rotation_model_used = target.rotation.valid;
      return command;
    }
    flight = ballistic.flight_time;
  }
  return {};
}
}  // namespace training
