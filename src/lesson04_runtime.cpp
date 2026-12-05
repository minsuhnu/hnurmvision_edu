#include "tracking_state.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <Eigen/Cholesky>
#include <filesystem>

namespace training {
namespace {
double seconds(TimePoint a, TimePoint b) {
  return std::chrono::duration<double>(a - b).count();
}
cv::Point2f center(const Armor& a) {
  return (a.corners[0] + a.corners[1] + a.corners[2] + a.corners[3]) * 0.25f;
}
// W5 A/B 现场开关：环境变量优先于 YAML，未设置/非法时原样返回 fallback。
// 用环境变量是为了不改配置文件就能在同一二进制上做 baseline/candidate 对照
//（仓库既有的 RM_TARGET_FILTER / RM_BALLISTIC_DRAG 也是同一套路）。
double environment_double(const char* name, double fallback) {
  const char* value = std::getenv(name);
  if (value == nullptr || *value == '\0') return fallback;
  char* end = nullptr;
  const double parsed = std::strtod(value, &end);
  if (end == nullptr || *end != '\0' || !std::isfinite(parsed)) return fallback;
  return parsed;
}
bool valid_armor(const Armor& a, const CameraCalibration& c) {
  for (auto p : a.corners)
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0 || p.y < 0 || p.x >= c.width ||
        p.y >= c.height)
      return false;
  const std::vector<cv::Point2f> p(a.corners.begin(), a.corners.end());
  return cv::isContourConvex(p) && cv::contourArea(p) > 4 && a.corners[0].x < a.corners[1].x &&
         a.corners[3].x < a.corners[2].x && a.corners[0].y < a.corners[3].y &&
         a.corners[1].y < a.corners[2].y;
}
Eigen::Vector3d eigen(const cv::Vec3d& a) {
  return {a[0], a[1], a[2]};
}
cv::Vec3d cvvec(const Eigen::Vector3d& a) {
  return {a.x(), a.y(), a.z()};
}
void lose(TrackingState& s) {
  // 注意：不在这里清空运动模型库。换板、短暂遮挡后模型仍然有效，清空会让
  // 旋转靶每 0.785 s 重新学习一次角速度（永远收敛不到 2 rad/s）。真正的
  // 长时间丢失/异常输入处会显式 reset。
  s.phase = TrackPhase::Lost;
  s.selected.reset();
  s.target.reset();
  s.history.clear();
  s.center_pose_camera.reset();
  s.model_pose_camera.reset();
  s.confirmations = 0;
  s.velocity_valid = false;
  s.stable_frames = 0;
  s.lateral_history.clear();
  // 真正丢失 = 重新捕获：滤波器与"旋转连续帧数"一起复位（否则旧的速度/协方差
  // 会被带到新目标上，平移靶换板/重捕后头几帧的提前量会错）。
  s.rotation_streak = 0;
  s.target_filter.reset();
  s.pnp_branch = PnpBranchState{};
}
std::optional<Target> miss(TrackingState& s, TimePoint t) {
  // 短时 coasting：遮挡/漏检不超过 coast_s 时用运动模型外推继续输出目标估计，
  // 让控制与开火链路不必为 1–3 帧的漏检付出 TEMP_LOST 的代价。6 m 静止靶实测
  // can_fire 只有 57–75%、TEMP_LOST 占 10–20%，这一项直接吃掉远处的分。
  {
    const double gap = seconds(t, s.last_seen);
    // 整车旋转模型可用时，coast 的允许时长与预测都由模型给出：四块板的相位是
    // 确定的，外推 120 ms 的板心误差只有 ω²R·Δt²/2 ≈ 2 mm，比 4.5 m 上低阈值
    // 重检的角点噪声小得多。换板瞬间的 2–3 帧漏检因此可以继续输出控制与开火。
    // 2026-12-02 优化候选：env RM_ROT_COAST_MS 可覆盖旋转模型 coast 时长（ms），
    // 用于 A/B 验证"用旋转模型跨过更长的观测空洞"，默认 0 = 使用 YAML。
    static const double rotation_coast_override = [] {
      const char* value = std::getenv("RM_ROT_COAST_MS");
      if (value == nullptr || *value == '\0') return 0.0;
      const double ms = std::atof(value);
      return (std::isfinite(ms) && ms >= 0.0 && ms <= 1000.0) ? ms / 1000.0 : 0.0;
    }();
    const bool rotation_coast = s.target && s.target->rotation.valid;
    const double coast =
        rotation_coast ? (rotation_coast_override > 0.0 ? rotation_coast_override
                                                        : s.parameters.coast_rotation_s)
                       : ((s.target && s.target->velocity.allFinite() &&
                           s.target->velocity.norm() < 0.25)
                              ? s.parameters.coast_static_s
                              : s.parameters.coast_s);
    if (s.phase == TrackPhase::Tracking && s.target && s.velocity_valid &&
        std::isfinite(gap) && gap > 1e-6 && gap <= coast) {
      Target coasted = *s.target;
      Eigen::Vector3d predicted = coasted.motion.valid ? coasted.motion.position_at(gap)
                                                       : coasted.position + coasted.velocity * gap;
      if (rotation_coast) {
        const double dt_anchor = std::chrono::duration<double>(t.time_since_epoch()).count() -
                                 coasted.rotation.anchor_t;
        double best = std::numeric_limits<double>::infinity();
        int slot = -1;
        for (int k = 0; k < 4; ++k) {
          const double d = (coasted.rotation.slot_center(0.0, k) - coasted.position).squaredNorm();
          if (d < best) { best = d; slot = k; }
        }
        if (slot >= 0 && best < 0.25 * 0.25) {
          const Eigen::Vector3d model = coasted.rotation.slot_center(dt_anchor, slot);
          if (model.allFinite()) predicted = model;
        }
      }
      if (predicted.allFinite()) {
        coasted.position = predicted;
        s.observed = true;  // 有可用的目标估计（外推），但本帧没有新观测
        s.diagnostic = "coast";
        return coasted;
      }
    }
  }
  s.stable_frames = 0;
  if (s.phase == TrackPhase::Detecting || s.phase == TrackPhase::Lost ||
      seconds(t, s.last_seen) > s.parameters.temp_lost_s) {
    lose(s);
    s.motion_bank.reset();
  } else
    s.phase = TrackPhase::TempLost;
  // 保留历史供重关联，本帧不输出观测。
  return std::nullopt;
}
// W3：网格精修参数解析辅助。YAML 可写同名键；环境变量覆盖优先级更高，
// 现场 A/B 只改环境变量即可（例如 RM_MESH_REFINE_MAX_ITERATIONS=6）。
bool flag_value(const char* text) {
  return text != nullptr && std::atoi(text) != 0;
}
int int_override(const char* name, int current) {
  const char* text = std::getenv(name);
  if (!text || *text == '\0')
    return current;
  char* end = nullptr;
  const long parsed = std::strtol(text, &end, 10);
  if (end == text || *end != '\0')
    return current;
  return static_cast<int>(parsed);
}
struct MeshFit {
  PnpPose pose;
  double cost = 0, rmse = 0;
};
// PnP 后投影灯条网格，拟合与第三讲相同定义的长轴端点，修正轮廓拟合偏差。
std::optional<MeshFit> refine_mesh(const LightbarModel& model, const Armor& armor,
                                   const CameraCalibration& c,
                                   const Eigen::Matrix3d& reference_from_camera,
                                   const TrackingParameters& parameters, const PnpCandidate& seed) {
  if (model.lamp_meshes[0].empty() || model.lamp_meshes[1].empty())
    return std::nullopt;
  using Parameters = Eigen::Matrix<double, 6, 1>;
  using Residual = Eigen::Matrix<double, 10, 1>;
  Parameters p;
  for (int i = 0; i < 3; ++i) {
    p[i] = seed.rvec_camera[i];
    p[i + 3] = seed.tvec_camera_m[i];
  }
  const auto residual = [&](const Parameters& x) -> std::optional<Residual> {
    if (!x.allFinite() || x[5] <= 0.1)
      return std::nullopt;
    cv::Vec3d rv(x[0], x[1], x[2]), tv(x[3], x[4], x[5]);
    cv::Matx33d R;
    cv::Rodrigues(rv, R);
    struct Bar {
      cv::Point2f mid, top, bottom;
    };
    std::array<Bar, 2> bars;
    for (int side = 0; side < 2; ++side) {
      for (const auto& pt : model.lamp_meshes[side])
        if ((R * cv::Vec3d(pt.x, pt.y, pt.z) + tv)[2] <= 0.05)
          return std::nullopt;
      std::vector<cv::Point2d> projected;
      cv::projectPoints(model.lamp_meshes[side], rv, tv, c.matrix, c.distortion, projected);
      std::vector<cv::Point2f> uv;
      uv.reserve(projected.size());
      for (const auto& point : projected)
        uv.emplace_back(point);
      const auto box = cv::minAreaRect(uv);
      cv::Point2f vertices[4];
      box.points(vertices);
      auto d = vertices[1] - vertices[0];
      const auto other = vertices[2] - vertices[1];
      if (cv::norm(other) > cv::norm(d))
        d = other;
      const double length = cv::norm(d);
      if (length < 1e-6)
        return std::nullopt;
      d *= 1.0 / length;
      if (d.y < 0)
        d *= -1;
      bars[side] = {box.center, box.center - d * static_cast<float>(length * .5),
                    box.center + d * static_cast<float>(length * .5)};
    }
    if (bars[0].mid.x > bars[1].mid.x)
      std::swap(bars[0], bars[1]);
    const std::array<cv::Point2f, 4> points{bars[0].top, bars[1].top, bars[1].bottom,
                                            bars[0].bottom};
    Residual r = Residual::Zero();
    for (int i = 0; i < 4; ++i) {
      r[i * 2] = points[i].x - armor.corners[i].x;
      r[i * 2 + 1] = points[i].y - armor.corners[i].y;
    }
    if (parameters.expected_model_normal_z) {
      const Eigen::Vector3d model_x =
          reference_from_camera * Eigen::Vector3d(R(0, 0), R(1, 0), R(2, 0));
      const Eigen::Vector3d model_z =
          reference_from_camera * Eigen::Vector3d(R(0, 2), R(1, 2), R(2, 2));
      r[8] = parameters.mounting_constraint_weight_px * model_x.z();
      r[9] = parameters.mounting_constraint_weight_px *
             (model_z.z() - *parameters.expected_model_normal_z);
    }
    return r;
  };
  auto r = residual(p);
  if (!r)
    return std::nullopt;
  double lambda = .01;
  // W3：最大迭代数由参数给出（默认 20 = 改动前硬编码值，行为完全一致）。
  const int max_iterations = std::clamp(parameters.mesh_refine_max_iterations, 1, 100);
  for (int iter = 0; iter < max_iterations; ++iter) {
    Eigen::Matrix<double, 10, 6> J;
    bool valid = true;
    for (int k = 0; k < 6; ++k) {
      Parameters delta = Parameters::Zero();
      delta[k] = 1e-4;
      auto plus = residual(p + delta), minus = residual(p - delta);
      if (!plus || !minus) {
        valid = false;
        break;
      }
      J.col(k) = (*plus - *minus) / 2e-4;
    }
    if (!valid)
      break;
    const Eigen::Matrix<double, 6, 6> H = J.transpose() * J;
    Eigen::Matrix<double, 6, 6> regularized = H;
    for (int k = 0; k < 6; ++k)
      regularized(k, k) += lambda * std::max(1e-6, H(k, k));
    const Parameters step = regularized.ldlt().solve(-J.transpose() * (*r));
    if (!step.allFinite() || step.norm() < 1e-8)
      break;
    auto next = residual(p + step);
    if (next && next->squaredNorm() < r->squaredNorm()) {
      p += step;
      r = next;
      lambda = std::max(1e-8, lambda / 3);
    } else
      lambda = std::min(1e10, lambda * 5);
  }
  MeshFit fit;
  cv::Rodrigues(cv::Vec3d(p[0], p[1], p[2]), fit.pose.rotation_camera_object);
  fit.pose.translation_camera_object_m = {p[3], p[4], p[5]};
  fit.cost = r->squaredNorm();
  fit.rmse = std::sqrt(r->head<8>().squaredNorm() / 4);
  return fit;
}
}  // namespace

namespace {
// 在参考系 x 上拟合单频正弦。旋转靶/平移靶的横向运动近似 x=A sin(wt+phi)+C；
// 该拟合只覆盖 yaw 提前量，y/z 仍由 MotionBank 或匀速外推提供。残差/振幅/
// 角速度任一不合格就不启用，避免把静态噪声拟合成大振幅。
void update_lateral_model(TrackingState& s, TimePoint now, Target& next) {
  next.lateral_valid = false;
  auto& history = s.lateral_history;
  while (!history.empty() && seconds(now, history.front().time) > s.parameters.lateral_window_s)
    history.pop_front();
  if (!s.parameters.lateral_model_enabled || history.size() < 40) return;
  const double span = seconds(now, history.front().time);
  if (!(span > 0.55)) return;
  std::vector<double> ts;
  std::vector<double> xs;
  ts.reserve(history.size());
  xs.reserve(history.size());
  for (const auto& sample : history) {
    ts.push_back(seconds(sample.time, now));
    xs.push_back(sample.position.x());
  }
  double best_residual = std::numeric_limits<double>::infinity();
  double best_omega = 0, best_a = 0, best_b = 0, best_c = 0;
  for (double omega = 0.8; omega <= 4.0; omega += 0.05) {
    Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < ts.size(); ++i) {
      const Eigen::Vector3d basis(std::sin(omega * ts[i]), std::cos(omega * ts[i]), 1.0);
      normal += basis * basis.transpose();
      rhs += basis * xs[i];
    }
    Eigen::LDLT<Eigen::Matrix3d> solver(normal);
    if (solver.info() != Eigen::Success) continue;
    const Eigen::Vector3d solution = solver.solve(rhs);
    if (!solution.allFinite()) continue;
    double residual = 0;
    for (std::size_t i = 0; i < ts.size(); ++i) {
      const double predicted = solution[0] * std::sin(omega * ts[i]) +
                               solution[1] * std::cos(omega * ts[i]) + solution[2];
      const double error = predicted - xs[i];
      residual += error * error;
    }
    residual = std::sqrt(residual / ts.size());
    if (residual < best_residual) {
      best_residual = residual;
      best_omega = omega;
      best_a = solution[0];
      best_b = solution[1];
      best_c = solution[2];
    }
  }
  const double amplitude = std::hypot(best_a, best_b);
  if (!std::isfinite(best_residual) || best_residual > s.parameters.lateral_max_residual_m ||
      !std::isfinite(amplitude) || amplitude < 0.03 || !std::isfinite(best_omega))
    return;
  const double current_fit = best_b + best_c;
  if (!std::isfinite(current_fit) || std::abs(current_fit - xs.back()) > 0.25) return;
  next.lateral_valid = true;
  next.lateral_omega = best_omega;
  next.lateral_a = best_a;
  next.lateral_b = best_b;
  next.lateral_c = best_c;
}
}  // namespace

TrackingState load_tracking_state(const std::string& path) {
  const auto y = YAML::LoadFile(path);
  YAML::Node meshes;
  if (y["lamp_mesh_file"])
    meshes = YAML::LoadFile(
        (std::filesystem::path(path).parent_path() / y["lamp_mesh_file"].as<std::string>())
            .string());
  TrackingState s;
  auto& p = s.parameters;
  p.prediction_horizon_ms = y["prediction_horizon_ms"].as<double>();
  p.reprojection_limit_px = y["reprojection_limit_px"].as<double>();
  p.association_gate_px = y["association_gate_px"].as<double>();
  p.max_speed_mps = y["max_speed_mps"].as<double>();
  p.max_gap_s = y["max_gap_s"].as<double>();
  p.temp_lost_s = y["temp_lost_s"].as<double>();
  p.velocity_window_s = y["velocity_window_s"].as<double>();
  p.confirm_frames = y["confirm_frames"].as<int>();
  {
    // 运动模型库参数（可选）：motion_model.enabled 用于 A/B 回退到匀速外推。
    MotionBank::Configuration motion;
    if (y["motion_model"]) {
      const auto node = y["motion_model"];
      motion.enabled = node["enabled"].as<bool>(true);
      if (node["validation_horizon_ms"])
        motion.validation_horizon_s = node["validation_horizon_ms"].as<double>() / 1000.0;
      if (node["sinusoid_window_ms"])
        motion.sinusoid_window_s = node["sinusoid_window_ms"].as<double>() / 1000.0;
      if (node["quadratic_window_ms"])
        motion.quadratic_window_s = node["quadratic_window_ms"].as<double>() / 1000.0;
      motion.turret_enabled = node["turret"].as<bool>(false);
      if (node["turret_min_rate_rad"])
        motion.turret_min_rate = node["turret_min_rate_rad"].as<double>();
      if (node["switch_gate_m"])
        motion.switch_gate_m = node["switch_gate_m"].as<double>();
      if (node["max_error_mm"])
        motion.max_error_m = node["max_error_mm"].as<double>() / 1000.0;
      // history_ms: 运动模型样本历史上限。历史版本硬编码 1.6 s，导致
      // sinusoid_window_ms>1600 时实际窗被静默截断（2.6 s 与 2.0 s 等价）。
      // 显式可配后，长窗需要同时把 history_ms 调大才会真正生效。
      if (node["history_ms"])
        motion.history_s = node["history_ms"].as<double>() / 1000.0;
      motion.smooth_range = node["smooth_range"].as<bool>(false);
    }
    // 2026-12-05 A/B：模型验证时域（默认沿用 YAML=200 ms）。实际命中提前量 =
    // image_age + aim_lead + lead_bias + 弹道飞行 ≈ 250–280 ms；用 260 ms 验证更接近
    // 真实落点误差，减少"二次模型在 200 ms 内局部占优、长时外推更差"的误选。
    motion.validation_horizon_s = environment_double(
        "RM_MOTION_VALID_HORIZON_MS", motion.validation_horizon_s * 1000.0) / 1000.0;
    if (!std::isfinite(motion.history_s) || motion.history_s < 0.5 || motion.history_s > 4.0)
      throw std::runtime_error("invalid motion model history_s");
    if (!std::isfinite(motion.validation_horizon_s) || motion.validation_horizon_s <= 0 ||
        motion.validation_horizon_s > 0.5 ||
        !std::isfinite(motion.sinusoid_window_s) || motion.sinusoid_window_s < 0.3 ||
        motion.sinusoid_window_s > 3.0 ||
        !std::isfinite(motion.quadratic_window_s) || motion.quadratic_window_s < 0.08 ||
        motion.quadratic_window_s > 0.8 ||
        !std::isfinite(motion.turret_min_rate) || motion.turret_min_rate < 0 ||
        !std::isfinite(motion.switch_gate_m) || motion.switch_gate_m <= 0 ||
        motion.switch_gate_m > 1.0 ||
        !std::isfinite(motion.max_error_m) || motion.max_error_m <= 0 ||
        motion.max_error_m > 1.0)
      throw std::runtime_error("invalid motion model parameter");
    s.motion_bank.configure(motion);
  }
  {
    // 整车旋转模型参数（可选）。
    RotationParameters rotation;
    if (const auto node = y["rotation_model"]) {
      rotation.enabled = node["enabled"].as<bool>(true);
      if (node["window_ms"]) rotation.window_s = node["window_ms"].as<double>() / 1000.0;
      if (node["min_window_ms"]) rotation.min_window_s = node["min_window_ms"].as<double>() / 1000.0;
      if (node["min_samples"]) rotation.min_samples = node["min_samples"].as<int>();
      if (node["nominal_radius_m"]) rotation.nominal_radius = node["nominal_radius_m"].as<double>();
      if (node["min_rate_rad"]) rotation.min_rate = node["min_rate_rad"].as<double>();
      if (node["max_rate_rad"]) rotation.max_rate = node["max_rate_rad"].as<double>();
      if (node["min_lateral_span_mm"])
        rotation.min_lateral_span_m = node["min_lateral_span_mm"].as<double>() / 1000.0;
      if (node["max_phase_residual_deg"])
        rotation.max_phase_residual_rad = node["max_phase_residual_deg"].as<double>() * kPi / 180.0;
      // W5 覆盖率相关参数：全部可选，缺省值 = 旧行为（见 rotation_model.hpp 注释）。
      if (node["max_gap_ms"]) rotation.max_gap_s = node["max_gap_ms"].as<double>() / 1000.0;
      if (node["max_depth_deviation_mm"])
        rotation.max_depth_deviation_m = node["max_depth_deviation_mm"].as<double>() / 1000.0;
      if (node["phase_max_lateral_ratio"])
        rotation.phase_max_lateral_ratio = node["phase_max_lateral_ratio"].as<double>();
      if (node["max_lateral_outlier_run"])
        rotation.max_lateral_outlier_run = node["max_lateral_outlier_run"].as<int>();
      if (node["latch_ms"]) rotation.latch_s = node["latch_ms"].as<double>() / 1000.0;
    }
    // A/B 现场覆盖（env 优先；不设置时与 YAML/默认值一致 = 旧行为）。
    rotation.max_depth_deviation_m = environment_double(
        "RM_ROTATION_MAX_DEPTH_DEV_M", rotation.max_depth_deviation_m);
    rotation.phase_max_lateral_ratio = environment_double(
        "RM_ROTATION_PHASE_MAX_LATERAL_RATIO", rotation.phase_max_lateral_ratio);
    rotation.max_lateral_outlier_run = static_cast<int>(environment_double(
        "RM_ROTATION_MAX_LATERAL_OUTLIER_RUN",
        static_cast<double>(rotation.max_lateral_outlier_run)));
    rotation.latch_s =
        environment_double("RM_ROTATION_LATCH_MS", rotation.latch_s * 1000.0) / 1000.0;
    if (!std::isfinite(rotation.window_s) || rotation.window_s < 0.3 || rotation.window_s > 3.0 ||
        !std::isfinite(rotation.min_window_s) || rotation.min_window_s < 0.1 ||
        rotation.min_window_s > rotation.window_s ||
        rotation.min_samples < 4 || rotation.min_samples > 200 ||
        !std::isfinite(rotation.nominal_radius) || rotation.nominal_radius < 0.05 ||
        rotation.nominal_radius > 0.6 ||
        !std::isfinite(rotation.min_rate) || rotation.min_rate < 0 ||
        !std::isfinite(rotation.max_rate) || rotation.max_rate <= rotation.min_rate ||
        !std::isfinite(rotation.min_lateral_span_m) || rotation.min_lateral_span_m <= 0 ||
        !std::isfinite(rotation.max_phase_residual_rad) || rotation.max_phase_residual_rad <= 0 ||
        !std::isfinite(rotation.max_gap_s) || rotation.max_gap_s < 0.02 ||
        rotation.max_gap_s > 0.6 || !std::isfinite(rotation.max_depth_deviation_m) ||
        rotation.max_depth_deviation_m < 0 || rotation.max_depth_deviation_m > 5.0 ||
        !std::isfinite(rotation.phase_max_lateral_ratio) ||
        rotation.phase_max_lateral_ratio < 0 || rotation.phase_max_lateral_ratio > 3.0 ||
        rotation.max_lateral_outlier_run < 0 || rotation.max_lateral_outlier_run > 300 ||
        !std::isfinite(rotation.latch_s) || rotation.latch_s < 0 || rotation.latch_s > 0.8)
      throw std::runtime_error("invalid rotation model parameter");
    p.rotation = rotation;
  }
  if (y["aim_vertical_bias_mm"]) p.aim_vertical_bias_m = y["aim_vertical_bias_mm"].as<double>() / 1000.0;
  if (y["aim_lead_bias_ms"]) p.aim_lead_bias_s = y["aim_lead_bias_ms"].as<double>() / 1000.0;
  if (y["aim_slot_hysteresis"]) p.aim_slot_hysteresis = y["aim_slot_hysteresis"].as<double>();
  if (y["aim_slot_lookahead_ms"]) p.aim_slot_lookahead_s = y["aim_slot_lookahead_ms"].as<double>() / 1000.0;
  if (y["pnp_joint_selection"]) p.pnp_joint_selection = y["pnp_joint_selection"].as<bool>();
  if (y["pnp_branch_margin_px"]) p.pnp_branch_margin_px = y["pnp_branch_margin_px"].as<double>();
  if (y["pnp_branch_switch_margin"]) p.pnp_branch_switch_margin = y["pnp_branch_switch_margin"].as<double>();
  if (!std::isfinite(p.aim_lead_bias_s) || p.aim_lead_bias_s < -0.1 || p.aim_lead_bias_s > 0.1)
    throw std::runtime_error("invalid aim lead bias");
  if (y["fire_min_facing"]) p.fire_min_facing = y["fire_min_facing"].as<double>();
  if (!std::isfinite(p.aim_vertical_bias_m) || std::abs(p.aim_vertical_bias_m) > 0.3)
    throw std::runtime_error("invalid aim vertical bias");
  if (!std::isfinite(p.fire_min_facing) || p.fire_min_facing < -1 || p.fire_min_facing > 1)
    throw std::runtime_error("invalid fire facing threshold");
  if (y["aim_lead_ms"]) p.aim_lead_s = y["aim_lead_ms"].as<double>() / 1000.0;
  if (y["fire_stable_frames"]) p.fire_stable_frames = y["fire_stable_frames"].as<int>();
  if (y["coast_ms"]) p.coast_s = y["coast_ms"].as<double>() / 1000.0;
  if (y["coast_static_ms"]) p.coast_static_s = y["coast_static_ms"].as<double>() / 1000.0;
  if (y["coast_rotation_ms"]) p.coast_rotation_s = y["coast_rotation_ms"].as<double>() / 1000.0;
  if (!std::isfinite(p.coast_rotation_s) || p.coast_rotation_s < 0 || p.coast_rotation_s > 0.35)
    throw std::runtime_error("invalid rotation coast duration");
  if (y["lateral_model_enabled"]) p.lateral_model_enabled = y["lateral_model_enabled"].as<bool>();
  if (y["lateral_window_ms"]) p.lateral_window_s = y["lateral_window_ms"].as<double>() / 1000.0;
  if (y["lateral_max_residual_mm"])
    p.lateral_max_residual_m = y["lateral_max_residual_mm"].as<double>() / 1000.0;
  p.mesh_refinement_enabled = y["mesh_refinement_enabled"].as<bool>(false);
  p.mesh_refine_fallback = y["mesh_refine_fallback"].as<bool>(false);
  if (y["mesh_refine_fallback_max_range_m"])
    p.mesh_refine_fallback_max_range_m = y["mesh_refine_fallback_max_range_m"].as<double>();
  if (!std::isfinite(p.mesh_refine_fallback_max_range_m) ||
      p.mesh_refine_fallback_max_range_m < 0.5 || p.mesh_refine_fallback_max_range_m > 8.0)
    throw std::runtime_error("invalid mesh_refine_fallback_max_range_m");
  // W3 网格精修降本参数（全部可选；缺省值 = 改动前行为，A/B 时才覆盖）。
  // YAML 同名键 < 环境变量 RM_MESH_REFINE_*（后者优先级最高）。
  if (y["mesh_refine_max_iterations"])
    p.mesh_refine_max_iterations = y["mesh_refine_max_iterations"].as<int>();
  if (y["mesh_refine_candidates"]) {
    const auto value = y["mesh_refine_candidates"].as<std::string>();
    if (value == "selected_only")
      p.mesh_refine_selected_only = true;
    else if (value != "all")
      throw std::runtime_error("invalid mesh_refine_candidates");
  }
  if (y["mesh_refine_skip_frames"])
    p.mesh_refine_skip_frames = y["mesh_refine_skip_frames"].as<int>();
  if (const char* value = std::getenv("RM_MESH_REFINEMENT"))
    p.mesh_refinement_enabled = flag_value(value);
  p.mesh_refine_max_iterations =
      int_override("RM_MESH_REFINE_MAX_ITERATIONS", p.mesh_refine_max_iterations);
  p.mesh_refine_skip_frames =
      int_override("RM_MESH_REFINE_SKIP_FRAMES", p.mesh_refine_skip_frames);
  if (const char* value = std::getenv("RM_MESH_REFINE_CANDIDATES")) {
    const std::string candidates(value);
    if (candidates == "selected_only")
      p.mesh_refine_selected_only = true;
    else if (candidates == "all")
      p.mesh_refine_selected_only = false;
    else
      throw std::runtime_error("invalid RM_MESH_REFINE_CANDIDATES");
  }
  if (p.mesh_refine_max_iterations < 1 || p.mesh_refine_max_iterations > 100 ||
      p.mesh_refine_skip_frames < 1 || p.mesh_refine_skip_frames > 20)
    throw std::runtime_error("invalid mesh refinement budget parameter");
  if (y["expected_model_normal_z"]) {
    p.expected_model_normal_z = y["expected_model_normal_z"].as<double>();
    p.normal_prior_weight_px = y["normal_prior_weight_px"].as<double>();
    if (!std::isfinite(*p.expected_model_normal_z) || std::abs(*p.expected_model_normal_z) > 1 ||
        !std::isfinite(p.normal_prior_weight_px) || p.normal_prior_weight_px < 0)
      throw std::runtime_error("invalid mounting prior");
  }
  for (double v : {p.prediction_horizon_ms, p.reprojection_limit_px, p.association_gate_px,
                   p.max_speed_mps, p.max_gap_s, p.temp_lost_s, p.velocity_window_s})
    if (!std::isfinite(v) || v <= 0)
      throw std::runtime_error("invalid lesson04 parameter");
  if (p.prediction_horizon_ms > 5000 || p.confirm_frames < 1 || p.confirm_frames > 100)
    throw std::runtime_error("invalid lesson04 horizon or confirmation count");
  if (!std::isfinite(p.aim_lead_s) || p.aim_lead_s < 0 || p.aim_lead_s > 0.2)
    throw std::runtime_error("invalid aim lead");
  if (p.fire_stable_frames < 0 || p.fire_stable_frames > 100)
    throw std::runtime_error("invalid fire stable frame count");
  if (!std::isfinite(p.coast_s) || p.coast_s < 0 || p.coast_s > 0.2)
    throw std::runtime_error("invalid coast duration");
  if (!std::isfinite(p.coast_static_s) || p.coast_static_s < 0 || p.coast_static_s > 0.3)
    throw std::runtime_error("invalid static coast duration");
  if (!std::isfinite(p.lateral_window_s) || p.lateral_window_s < 0.3 ||
      p.lateral_window_s > 3.0 || !std::isfinite(p.lateral_max_residual_m) ||
      p.lateral_max_residual_m <= 0 || p.lateral_max_residual_m > 0.5)
    throw std::runtime_error("invalid lateral model parameter");
  for (int size = 0; size < 2; ++size) {
    auto m = y["models"][size == 0 ? "small" : "large"];
    if (!m)
      continue;
    LightbarModel model;
    auto& in = model.prototype;
    in.source = PnpInputSource::ApproximateLightbarEndpoints;
    in.approximate_pairing_declared = true;
    in.model_size = size == 0 ? PnpModelSize::Small : PnpModelSize::Large;
    in.object_length_unit = PnpLengthUnit::Metres;
    in.image_unit = PnpImageUnit::Pixels;
    in.model_name = m["name"].as<std::string>();
    in.model_version = m["version"].as<std::string>();
    in.asset_sha256 = m["asset_sha256"].as<std::string>();
    in.object_frame = "virtual_lightbar_endpoint_plane";
    if (m["points_m"].size() != 4 || m["center_from_model_rotation"].size() != 9 ||
        m["center_from_model_translation_m"].size() != 3)
      throw std::runtime_error("invalid lightbar model dimensions");
    for (int i = 0; i < 4; ++i) {
      const auto xyz = m["points_m"][i].as<std::vector<double>>();
      if (xyz.size() != 3)
        throw std::runtime_error("invalid model point");
      in.points[i].object_point_m = {xyz[0], xyz[1], xyz[2]};
      in.points[i].feature_id = i;
    }
    for (int i = 0; i < 9; ++i)
      model.center_from_model_rotation.val[i] = m["center_from_model_rotation"][i].as<double>();
    for (int i = 0; i < 3; ++i)
      model.center_from_model_translation_m[i] =
          m["center_from_model_translation_m"][i].as<double>();
    if (!marker_pose_to_center(PnpPose{}, model.center_from_model_rotation,
                               model.center_from_model_translation_m))
      throw std::runtime_error("invalid lightbar to CENTER transform");
    p.models[size] = model;
    const auto vertices = meshes ? meshes[size == 0 ? "small" : "large"] : m["lamp_meshes_m"];
    if (vertices) {
      if (vertices.size() != 2)
        throw std::runtime_error("need exactly two lamp meshes");
      for (int side = 0; side < 2; ++side)
        for (const auto& xyz : vertices[side]) {
          if (xyz.size() != 3)
            throw std::runtime_error("invalid mesh vertex");
          cv::Point3d point(xyz[0].as<double>(), xyz[1].as<double>(), xyz[2].as<double>());
          if (!std::isfinite(point.x + point.y + point.z))
            throw std::runtime_error("nonfinite mesh vertex");
          p.models[size]->lamp_meshes[side].push_back(point);
        }
    }
  }
  s.rotation_estimator.configure(s.parameters.rotation);
  // ---- 目标滤波器参数（历史版本恒用默认值，YAML 的 target_filter 段被忽略）----
  {
    TargetFilterParameters filter;
    if (const auto node = y["target_filter"]) {
      if (node["lateral_sigma_mm"])
        filter.lateral_sigma_m = node["lateral_sigma_mm"].as<double>() / 1000.0;
      if (node["depth_sigma_mm"])
        filter.depth_sigma_m = node["depth_sigma_mm"].as<double>() / 1000.0;
      if (node["accel_psd"]) filter.accel_psd = node["accel_psd"].as<double>();
      if (node["max_gap_ms"]) filter.max_gap_s = node["max_gap_ms"].as<double>() / 1000.0;
      if (node["lateral_outlier_mm"])
        filter.lateral_outlier_m = node["lateral_outlier_mm"].as<double>() / 1000.0;
    }
    if (!std::isfinite(filter.lateral_sigma_m) || filter.lateral_sigma_m < 0.002 ||
        filter.lateral_sigma_m > 0.2 ||
        !std::isfinite(filter.depth_sigma_m) || filter.depth_sigma_m < 0.02 ||
        filter.depth_sigma_m > 2.0 ||
        !std::isfinite(filter.accel_psd) || filter.accel_psd < 0.1 || filter.accel_psd > 50 ||
        !std::isfinite(filter.max_gap_s) || filter.max_gap_s < 0.05 || filter.max_gap_s > 1.0 ||
        !std::isfinite(filter.lateral_outlier_m) || filter.lateral_outlier_m < 0.01 ||
        filter.lateral_outlier_m > 0.5)
      throw std::runtime_error("invalid target filter parameter");
    s.target_filter.configure(filter);
  }
  // ---- 观测距离上限（历史版本只有字段没有实现）----
  if (y["max_target_range_m"]) {
    p.max_target_range_m = y["max_target_range_m"].as<double>();
    if (!std::isfinite(p.max_target_range_m) || p.max_target_range_m < 1.0 ||
        p.max_target_range_m > 50.0)
      throw std::runtime_error("invalid max_target_range_m");
  }
  std::fprintf(stderr,
               "[tracking] target_filter lateral=%.1fmm depth=%.1fmm accel_psd=%.2f "
               "max_gap=%.0fms outlier=%.1fmm; motion history=%.2fs sinusoid=%.2fs "
               "max_error=%.0fmm; max_target_range=%.2fm\n",
               s.target_filter.parameters().lateral_sigma_m * 1000.0,
               s.target_filter.parameters().depth_sigma_m * 1000.0,
               s.target_filter.parameters().accel_psd,
               s.target_filter.parameters().max_gap_s * 1000.0,
               s.target_filter.parameters().lateral_outlier_m * 1000.0,
               s.motion_bank.configuration().history_s,
               s.motion_bank.configuration().sinusoid_window_s,
               s.motion_bank.configuration().max_error_m * 1000.0,
               s.parameters.max_target_range_m);
  std::fprintf(stderr,
               "[tracking] coast ms: motion=%.0f static=%.0f rotation=%.0f; "
               "aim vertical_bias=%.1fmm lead=%.1fms lead_bias=%.1fms slot_hyst=%.2f\n",
               s.parameters.coast_s * 1000.0, s.parameters.coast_static_s * 1000.0,
               s.parameters.coast_rotation_s * 1000.0,
               s.parameters.aim_vertical_bias_m * 1000.0,
               s.parameters.aim_lead_s * 1000.0,
               s.parameters.aim_lead_bias_s * 1000.0,
               s.parameters.aim_slot_hysteresis);
  std::fprintf(stderr, "[tracking] mesh_refinement=%d fallback=%d fallback_max_range=%.2fm\n",
               s.parameters.mesh_refinement_enabled ? 1 : 0,
               s.parameters.mesh_refine_fallback ? 1 : 0,
               s.parameters.mesh_refine_fallback_max_range_m);
  std::fprintf(stderr,
               "[tracking] rotation_model enabled=%d window=%.2fs min_window=%.2fs samples=%d "
               "radius=%.3f rate=[%.2f,%.2f] phase_res=%.3f span=%.3f "
               "gap=%.3fs depth_dev=%.3fm lateral_ratio=%.2f outlier_run=%d latch=%.3fs\n",
               s.parameters.rotation.enabled ? 1 : 0, s.parameters.rotation.window_s,
               s.parameters.rotation.min_window_s, s.parameters.rotation.min_samples,
               s.parameters.rotation.nominal_radius, s.parameters.rotation.min_rate,
               s.parameters.rotation.max_rate, s.parameters.rotation.max_phase_residual_rad,
                s.parameters.rotation.min_lateral_span_m, s.parameters.rotation.max_gap_s,
                s.parameters.rotation.max_depth_deviation_m,
                s.parameters.rotation.phase_max_lateral_ratio,
                s.parameters.rotation.max_lateral_outlier_run, s.parameters.rotation.latch_s);
  // W3：启动即打印实际生效的网格精修预算，便于现场/A/B 核对 YAML、env 是否生效。
  std::fprintf(stderr,
               "[tracking] mesh_refine enabled=%d max_iterations=%d candidates=%s "
               "skip_frames=%d\n",
               s.parameters.mesh_refinement_enabled ? 1 : 0,
               s.parameters.mesh_refine_max_iterations,
               s.parameters.mesh_refine_selected_only ? "selected_only" : "all",
               s.parameters.mesh_refine_skip_frames);
  return s;
}

const char* track_phase_name(TrackPhase p) {
  switch (p) {
    case TrackPhase::Lost:
      return "LOST";
    case TrackPhase::Detecting:
      return "DETECTING";
    case TrackPhase::Tracking:
      return "TRACKING";
    case TrackPhase::TempLost:
      return "TEMP_LOST";
  }
  return "INVALID";
}

namespace {
double steady_seconds(TimePoint t) {
  return std::chrono::duration<double>(t.time_since_epoch()).count();
}

// 用整车旋转模型预测"当前锁定那块板"在 dt 后的板心：取 anchor 时刻离当前
// 观测最近的槽位再外推。槽位编号只在该估计内部有意义，所以不做编号匹配，
// 避免估计器重建时槽位分支翻转把锚点甩到另一块板上。
std::optional<Eigen::Vector3d> rotation_tracked_position(const RotationEstimate& rotation,
                                                         const Eigen::Vector3d& position,
                                                         double dt) {
  if (!rotation.valid) return std::nullopt;
  int best_slot = -1;
  double best_distance = std::numeric_limits<double>::infinity();
  for (int slot = 0; slot < 4; ++slot) {
    const double distance = (rotation.slot_center(0.0, slot) - position).squaredNorm();
    if (distance < best_distance) {
      best_distance = distance;
      best_slot = slot;
    }
  }
  if (best_slot < 0 || best_distance > 0.25 * 0.25) return std::nullopt;
  const Eigen::Vector3d predicted = rotation.slot_center(dt, best_slot);
  if (!predicted.allFinite()) return std::nullopt;
  return predicted;
}

// 把一次观测匹配到模型的某个槽位；返回 -1 表示与模型不一致。
int match_rotation_slot(const RotationEstimate& rotation, const Eigen::Vector3d& position,
                        double dt, double gate_m) {
  if (!rotation.valid) return -1;
  int best_slot = -1;
  double best_distance = std::numeric_limits<double>::infinity();
  for (int slot = 0; slot < 4; ++slot) {
    const double distance = (rotation.slot_center(dt, slot) - position).squaredNorm();
    if (distance < best_distance) {
      best_distance = distance;
      best_slot = slot;
    }
  }
  return best_distance <= gate_m * gate_m ? best_slot : -1;
}

// 只比较"垂直于视线"方向的偏差：单目 PnP 的深度噪声（沿视线 p90≈0.13–0.20 m）
// 会把 0.12 m 的 3D 槽位门打穿，导致重捕首帧/换板帧无法匹配到模型槽位。
// 横向分量不受深度噪声影响（4.5 m 旋转靶实测板心横向 σ≈2 cm），因此用横向量
// 做槽位匹配对"模型速度旁路"和"深度跳变重捕守卫"都更稳。
// 旋转模型"可作为控制依据"的结构性判据：真实旋转靶 ω≈2 rad/s、距离≈4.5 m；
// 静止远靶（6 m）偶发伪 valid（ω≈0.83、center≈5.7 m、samples≈37）时，若把它
// 当作 latch/ROI/速度来源，会形成"伪模型→ROI 观测→再喂模型"的自激环路。
// 这里用与场景无关的物理量（ω 下限、距离包线）挡住非旋转靶的伪模型；真实旋转
// 帧 ω≥1.67、center≈4.5 m，全部通过。
bool rotation_model_control_plausible(const RotationEstimate& rotation) {
  if (!rotation.valid || !std::isfinite(rotation.omega)) return false;
  if (std::abs(rotation.omega) < 1.2) return false;
  const double range = rotation.center.norm();
  return std::isfinite(range) && range > 2.0 && range < 5.6 && rotation.samples >= 20;
}
// 平移靶是单频正弦，MotionBank 会给出 SINUSOID/QUADRATIC；旋转靶的圆周运动
// 无法用这些模型表达，真实旋转帧 motion=NONE（2645/2647 帧实测）。因此若当前
// 运动模型是正弦/二次，说明目标是平移靶，旋转专属的 ROI/速度旁路不应生效。
bool rotation_flags_motion_compatible(const TrackingState& s) {
  const auto motion = s.motion_bank.current();
  return !(motion && motion->valid &&
           (motion->kind == MotionKind::Sinusoid || motion->kind == MotionKind::Quadratic));
}
int match_rotation_slot_transverse(const RotationEstimate& rotation,
                                   const Eigen::Vector3d& position, double dt, double gate_m) {
  if (!rotation.valid) return -1;
  const double range = position.norm();
  const Eigen::Vector3d los = range > 1e-6 ? position / range : Eigen::Vector3d(1, 0, 0);
  int best_slot = -1;
  double best_distance = std::numeric_limits<double>::infinity();
  for (int slot = 0; slot < 4; ++slot) {
    const Eigen::Vector3d delta = rotation.slot_center(dt, slot) - position;
    const double transverse = (delta - delta.dot(los) * los).norm();
    if (transverse < best_distance) {
      best_distance = transverse;
      best_slot = slot;
    }
  }
  return best_distance <= gate_m ? best_slot : -1;
}
}  // namespace

std::optional<Target> update_lightbar_track(const std::vector<Armor>& armors, TimePoint t,
                                            const Eigen::Quaterniond& imu,
                                            const CameraCalibration& c, TrackingState& s) {
  s.current_pnp_observations.clear();
  s.observed = false;
  s.diagnostic.clear();
  s.mesh_refinement_used = false;
  s.reacquired_this_frame = false;
  if (s.last_call != TimePoint{} && t <= s.last_call) {
    s.diagnostic = "non-increasing timestamp; frame ignored";
    return std::nullopt;
  }
  if (t == TimePoint{} || !imu.coeffs().allFinite() || imu.norm() < 1e-6 ||
      !c.camera_to_gimbal.allFinite() || !c.camera_to_gimbal_translation.allFinite() ||
      (c.camera_to_gimbal.transpose() * c.camera_to_gimbal - Eigen::Matrix3d::Identity()).norm() >
          1e-6 ||
      std::abs(c.camera_to_gimbal.determinant() - 1) > 1e-6) {
    lose(s);
    s.motion_bank.reset();
    s.diagnostic = "invalid time or extrinsics";
    return std::nullopt;
  }
  if (s.last_call != TimePoint{} && seconds(t, s.last_call) > s.parameters.max_gap_s) {
    lose(s);
    s.motion_bank.reset();
  }
  s.last_call = t;
  if (s.phase != TrackPhase::Lost && seconds(t, s.last_seen) > s.parameters.temp_lost_s)
    lose(s);
  // 先选板；已有目标时，将匀速预测投影到当前图像作为关联中心。
  // 两遍选板：第一遍按锁定预测关联；若失败（旋转靶换板时相邻板接管观测、
  // 旧锚点落在两板之间），立即放开锁定、从图像中心重捕，避免 0.3s 的
  // TEMP_LOST 空转。换板在 4 板 90° 间隔、2 rad/s 下每 ~0.8s 发生一次。
  const Eigen::Matrix3d R = imu.normalized().toRotationMatrix() * c.camera_to_gimbal;
  const Eigen::Vector3d offset = imu.normalized() * c.camera_to_gimbal_translation;
  const cv::Point2f image_center(c.width * 0.5f, c.height * 0.5f);
  const char* reacquire_reason = nullptr;
  // 多槽位关联（env RM_MULTISLOT_ASSOC=1，默认关 = 旧行为）：旋转靶每 0.785 s 换一块板，
  // 旧实现只把"上一帧那块板"的预测位置作为关联锚点，换板瞬间新板必然落在 association_gate_px
  // 之外 → 判"关联失败"→ lose() → 重捕（实测旋转会话 2717 帧里 101 帧，占 3.7%，且每次
  // 重捕都要重新收敛速度）。打开后同时用整车模型的四个槽位预测做关联锚点：换板只是槽位
  // 变化，不再触发重捕；同时恒存在一个"合法槽位"锚点，可挡掉 8–15 m 的远物伪板
  //（"observation beyond max target range" 在旋转会话占 2.6%）。
  // 默认开启（A/B：旋转 control 80.6%→81.3%、rotation_used 71.2%→73.0%、
  // 板心 abs 误差 p50 2.14→1.58 cm）；RM_MULTISLOT_ASSOC=0 可回退旧行为。
  static const bool multi_slot_association = [] {
    const char* value = std::getenv("RM_MULTISLOT_ASSOC");
    return value == nullptr || std::string(value) != "0";
  }();
  // 伪候选拒绝（A/B 开关 RM_REJECT_FAKE_ARMOR，默认关 = 旧行为）：平移靶在"真板
  // 漏检 1 帧 + 只剩远处/场地伪候选"时会从图像中心重捕到伪板，伪板 PnP 距离
  // 5.4–8 m、随后 lose() → motion_bank.reset()，正弦模型 0.3–0.6 s 内退回匀速，
  // 在平移端点外扩 5–12 cm（实测 25 发未中里 13 发来自这一链路）。伪板同窗
  // conf≈0.36–0.37、bar_h≈1.20–1.41；真板同窗 conf≥0.56、bar_h≥2.45。
  // 只在"从图像中心选板"（未锁定）时过滤，正常跟踪的锁定关联不受影响。
  static const bool reject_fake_armor = [] {
    const char* value = std::getenv("RM_REJECT_FAKE_ARMOR");
    return value != nullptr && *value != '\0' && std::string(value) != "0";
  }();
  auto project_gimbal_point = [&](const Eigen::Vector3d& point, cv::Point2f* out) {
    const Eigen::Vector3d pc = R.transpose() * (point - offset);
    if (!(pc.z() > 0) || !pc.allFinite()) return false;
    std::vector<cv::Point2d> uv;
    cv::projectPoints(std::vector<cv::Point3d>{{pc.x(), pc.y(), pc.z()}}, cv::Vec3d{}, cv::Vec3d{},
                      c.matrix, c.distortion, uv);
    *out = cv::Point2f(uv[0]);
    return true;
  };
  const Armor* chosen = nullptr;
  for (int pass = 0; pass < 2 && !chosen; ++pass) {
    const bool locked =
        pass == 0 && s.parameters.continuous_association && s.selected && s.target;
    std::vector<cv::Point2f> anchors;
    anchors.reserve(5);
    if (locked) {
      Eigen::Vector3d predicted = s.target->position + s.target->velocity * seconds(t, s.last_seen);
      bool have_prediction = true;
      if (const auto model = rotation_tracked_position(
              s.target->rotation, s.target->position, steady_seconds(t) - s.target->rotation.anchor_t))
        predicted = *model;
      cv::Point2f projected;
      if (project_gimbal_point(predicted, &projected)) anchors.push_back(projected);
      else have_prediction = false;
      if (multi_slot_association && s.target->rotation.valid) {
        const double slot_dt = steady_seconds(t) - s.target->rotation.anchor_t;
        for (int slot = 0; slot < 4; ++slot) {
          const Eigen::Vector3d slot_center = s.target->rotation.slot_center(slot_dt, slot);
          cv::Point2f slot_px;
          if (project_gimbal_point(slot_center, &slot_px)) anchors.push_back(slot_px);
        }
      }
      if (anchors.empty()) anchors.push_back(have_prediction ? center(*s.selected) : image_center);
    } else {
      anchors.push_back(image_center);
    }
    double best = std::numeric_limits<double>::infinity();
    for (const auto& a : armors) {
      if (!valid_armor(a, c))
        continue;
      if (reject_fake_armor && !locked && a.confidence < 0.5 && a.bar_horizontal < 1.8)
        continue;
      // 关联只要求"大/小"一致，不要求 class_id 一致：神经网络分类器在斜视板上
      // 会逐帧抖动（small/large 置信度接近时），按 class_id 过滤会让关联反复失败、
      // 每帧重捕（hybrid 线实测）。板的类型已由比例门限约束，PnP 用哪套尺寸由
      // 当前候选的 large 标志决定，不需要在这里重复限制。
      if (locked && a.large_armor != s.selected->large_armor)
        continue;
      double d;
      if (locked) {
        // 到最近关联锚点的距离：锚点 0 = 上一帧那块板的预测位置，其余 = 整车模型
        // 四个槽位的预测位置（仅 RM_MULTISLOT_ASSOC=1 时存在）。
        d = std::numeric_limits<double>::infinity();
        for (const auto& anchor : anchors) d = std::min(d, cv::norm(center(a) - anchor));
        if (d > s.parameters.association_gate_px)
          continue;
      } else {
        d = cv::norm(center(a) - anchors.front());
      }
      if (d < best) {
        best = d;
        chosen = &a;
      }
    }
    // 2026-12-02 优化（默认开；RM_ROT_ASSOC_KEEP=0 回退旧行为）：
    // 旋转模型有效时关联失败不再 lose()，改用模型 coast 维持控制/开火。
    static const bool rot_assoc_keep = [] {
      const char* value = std::getenv("RM_ROT_ASSOC_KEEP");
      return value == nullptr || *value == '\0' || std::string(value) != "0";
    }();
    if (!chosen && locked && !armors.empty()) {
      // 有检测但关联失败 = 换板/目标跳变：清空旧板状态，下一遍从图像中心
      // 选最新可见板。若完全没有检测（短时遮挡），保持 TEMP_LOST 语义，
      // 让同一目标在门限内可以恢复。
      // 2026-12-02 优化候选（env RM_ROT_ASSOC_KEEP=1）：整车旋转模型有效且物理
      // 合理时，关联失败更可能是"真板斜视漏检 + 场地伪候选"而不是目标跳变；
      // 此时保留跟踪，用旋转模型 coast 维持控制，不再 lose 后从图像中心重捕。
      const bool keep_rotation_track =
          rot_assoc_keep && s.target && s.target->rotation.valid &&
          rotation_model_control_plausible(s.target->rotation) &&
          rotation_flags_motion_compatible(s) && seconds(t, s.last_seen) <= 0.40;
      if (!keep_rotation_track) {
        lose(s);
        s.reacquired_this_frame = true;
        reacquire_reason = "association";
      } else {
        s.diagnostic = "association miss kept by rotation model";
        return miss(s, t);
      }
    }
  }
  if (!chosen) {
    s.diagnostic = "no associated detection";
    return miss(s, t);
  }
  const auto& model = s.parameters.models[chosen->large_armor ? 1 : 0];
  if (!model) {
    s.diagnostic = "no declared observation model";
    return miss(s, t);
  }
  auto in = model->prototype;
  in.timestamp = t;
  for (int i = 0; i < 4; ++i)
    in.points[i].image_point_px = chosen->corners[i];
  PnpOptions opt;
  opt.max_reprojection_rmse_px = s.parameters.reprojection_limit_px;
  opt.include_iterative = s.parameters.pnp_joint_selection;
  auto result = solve_pnp_observation(in, c, opt);
  const PnpCandidate* selected = nullptr;
  double score = std::numeric_limits<double>::infinity();
  // 按"候选下标"记录 rank（含被跳过的候选），供支解联合选解按同一索引取用。
  double ranks[64] = {0};
  std::size_t rank_count = 0;
  for (std::size_t candidate_index = 0; candidate_index < result.candidates.size();
       ++candidate_index) {
    const auto& candidate = result.candidates[candidate_index];
    if (!candidate.finite || !candidate.positive_depth ||
        !candidate.passes_caller_reprojection_limit)
      continue;
    // 用残差、安装角度和上一帧位置对候选排序。
    double rank = candidate.reprojection_rmse_px;
    if (s.parameters.expected_model_normal_z) {
      const Eigen::Vector3d normal = R * Eigen::Vector3d(candidate.rotation_camera_object(0, 2),
                                                         candidate.rotation_camera_object(1, 2),
                                                         candidate.rotation_camera_object(2, 2));
      rank += s.parameters.normal_prior_weight_px *
              std::abs(normal.z() - *s.parameters.expected_model_normal_z);
    }
    if (s.model_pose_camera && rank < 0.5)
      rank += 0.02 *
              cv::norm(candidate.tvec_camera_m - s.model_pose_camera->translation_camera_object_m);
    if (candidate_index < 64) ranks[candidate_index] = rank;
    ++rank_count;
    if (rank < score) {
      score = rank;
      selected = &candidate;
    }
  }
  // ---- PnP 支解联合选解（默认关）----
  // 斜视板上 IPPE 的镜像解会造成 yaw 跳变（蒙特卡洛：3 m/55° 时错支 21%、yaw p90 110°）。
  // 这里把"每帧证据"积累成泄漏积分，用多帧投票决定选哪一支，再叠加"与上一帧姿态连续"
  // 的迟滞。只在开关打开时执行；关闭时行为与旧实现完全一致。
  if (s.parameters.pnp_joint_selection && selected) {
    std::vector<const PnpCandidate*> pool;
    std::vector<double> pool_rank;
    std::size_t index = 0;
    for (const auto& candidate : result.candidates) {
      if (!candidate.finite || !candidate.positive_depth ||
          !candidate.passes_caller_reprojection_limit) {
        ++index;
        continue;
      }
      pool.push_back(&candidate);
      pool_rank.push_back(ranks[std::min<std::size_t>(index, 63)]);
      ++index;
    }
    if (pool.size() >= 2) {
      auto angle_between = [](const cv::Matx33d& a, const cv::Matx33d& b) {
        const cv::Matx33d rel = a.t() * b;
        const double cosine = std::clamp((cv::trace(cv::Mat(rel))[0] - 1.0) / 2.0, -1.0, 1.0);
        return std::acos(cosine);
      };
      if (!s.pnp_branch.initialized) {
        // 用前两个候选初始化两支参考姿态（IPPE 的镜像双解）。
        s.pnp_branch.reference[0] = pool[0]->rotation_camera_object;
        s.pnp_branch.reference[1] = pool[1]->rotation_camera_object;
        s.pnp_branch.initialized = true;
        s.pnp_branch.score = 0.0;
      } else {
        // 换板检测：旋转靶每 0.785 s 换一块板，换板后"上一帧姿态"属于另一块板，
        // 两支参考姿态都失效。若本帧最优候选与两支参考都相差 > 60°，说明换了板，
        // 重新用当前候选初始化两支参考（否则时序迟滞会把选解锁在旧板的错支上，
        // 实测旋转靶 59.1% -> 53.5%）。
        const double d0 = angle_between(s.pnp_branch.reference[0], pool[0]->rotation_camera_object);
        const double d1 = angle_between(s.pnp_branch.reference[1], pool[0]->rotation_camera_object);
        if (std::min(d0, d1) > 1.05) {
          s.pnp_branch.reference[0] = pool[0]->rotation_camera_object;
          s.pnp_branch.reference[1] = pool[pool.size() >= 2 ? 1 : 0]->rotation_camera_object;
          s.pnp_branch.score = 0.0;
        }
      }
      double branch_rank[2] = {std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::infinity()};
      const PnpCandidate* branch_best[2] = {nullptr, nullptr};
      for (std::size_t i = 0; i < pool.size(); ++i) {
        const double d0 = angle_between(s.pnp_branch.reference[0], pool[i]->rotation_camera_object);
        const double d1 = angle_between(s.pnp_branch.reference[1], pool[i]->rotation_camera_object);
        const int branch = d0 <= d1 ? 0 : 1;
        if (pool_rank[i] < branch_rank[branch]) {
          branch_rank[branch] = pool_rank[i];
          branch_best[branch] = pool[i];
        }
      }
      if (std::isfinite(branch_rank[0]) && std::isfinite(branch_rank[1])) {
        const double evidence = std::clamp(branch_rank[1] - branch_rank[0], -2.0, 2.0);
        s.pnp_branch.score = std::clamp(s.pnp_branch.decay * s.pnp_branch.score + evidence,
                                        -s.pnp_branch.limit, s.pnp_branch.limit);
      }
      const int preferred = s.pnp_branch.score > s.parameters.pnp_branch_switch_margin ? 0
                            : (s.pnp_branch.score < -s.parameters.pnp_branch_switch_margin ? 1 : -1);
      int consistent = -1;
      double consistent_rank = std::numeric_limits<double>::infinity();
      if (s.model_pose_camera) {
        for (std::size_t i = 0; i < pool.size(); ++i) {
          if (angle_between(s.model_pose_camera->rotation_camera_object,
                            pool[i]->rotation_camera_object) <= 0.45 &&
              pool_rank[i] < consistent_rank) {
            consistent_rank = pool_rank[i];
            consistent = static_cast<int>(i);
          }
        }
      }
      if (preferred >= 0 && branch_best[preferred] &&
          branch_rank[preferred] <= score + s.parameters.pnp_branch_margin_px) {
        selected = branch_best[preferred];
      } else if (consistent >= 0 && consistent_rank <= score + s.parameters.pnp_branch_margin_px) {
        selected = pool[static_cast<std::size_t>(consistent)];
      }
      // 参考姿态朝本帧各支最优者做 EMA（抑制单帧噪声导致的错配）。
      for (int k = 0; k < 2; ++k) {
        if (!branch_best[k]) continue;
        const cv::Matx33d& r = branch_best[k]->rotation_camera_object;
        s.pnp_branch.reference[k] = cv::Matx33d(
            0.65 * s.pnp_branch.reference[k](0, 0) + 0.35 * r(0, 0),
            0.65 * s.pnp_branch.reference[k](0, 1) + 0.35 * r(0, 1),
            0.65 * s.pnp_branch.reference[k](0, 2) + 0.35 * r(0, 2),
            0.65 * s.pnp_branch.reference[k](1, 0) + 0.35 * r(1, 0),
            0.65 * s.pnp_branch.reference[k](1, 1) + 0.35 * r(1, 1),
            0.65 * s.pnp_branch.reference[k](1, 2) + 0.35 * r(1, 2),
            0.65 * s.pnp_branch.reference[k](2, 0) + 0.35 * r(2, 0),
            0.65 * s.pnp_branch.reference[k](2, 1) + 0.35 * r(2, 1),
            0.65 * s.pnp_branch.reference[k](2, 2) + 0.35 * r(2, 2));
      }
    }
  }

  if (!selected) {
    // 防御：PnP 候选可能全部被过滤（退化灯条/强反光/极远极近）。此前这里直接解引用
    // 空指针导致 SIGSEGV（2026-11-26 验收复现 8 次，bloom=0.5 可 100% 触发）。
    s.diagnostic = "no feasible PnP candidate";
    s.current_pnp_observations.push_back(std::move(result));
    return miss(s, t);
  }
  PnpPose model_pose{selected->rotation_camera_object, selected->tvec_camera_m};
  if (s.parameters.mesh_refinement_enabled) {
    // W3 降频：mesh_refine_skip_frames=1（默认）时恒为 true 且不递增计数，
    // 与改动前完全一致；>1 时非精修帧直接使用本帧 PnP 选中位姿。
    bool refine_now = true;
    if (s.parameters.mesh_refine_skip_frames > 1) {
      refine_now =
          s.mesh_refine_tick % static_cast<std::uint64_t>(s.parameters.mesh_refine_skip_frames) == 0;
      ++s.mesh_refine_tick;
    }
    if (refine_now) {
      std::optional<MeshFit> fit;
      if (s.parameters.mesh_refine_selected_only) {
        // W3：只精修排序选中的 1 个候选（IPPE 通常输出 2 个，开销约减半）。
        fit = refine_mesh(*model, *chosen, c, R, s.parameters, *selected);
      } else {
        for (const auto& candidate : result.candidates) {
          if (!candidate.finite || !candidate.positive_depth ||
              !candidate.passes_caller_reprojection_limit)
            continue;
          auto next = refine_mesh(*model, *chosen, c, R, s.parameters, candidate);
          if (next && (!fit || next->cost < fit->cost))
            fit = next;
        }
      }
      if (!fit || fit->rmse > s.parameters.reprojection_limit_px) {
        // W6 近距离近似位姿回退（默认关，A/B 开关）：精修对端点近似模型失配，
        // 但最优候选本身重投影合格时保住跟踪（用于 2 m 近端包线）。
        const double pnp_range = cv::norm(selected->tvec_camera_m);
        const bool fallback = s.parameters.mesh_refine_fallback && std::isfinite(pnp_range) &&
                              pnp_range <= s.parameters.mesh_refine_fallback_max_range_m &&
                              selected->passes_caller_reprojection_limit;
        if (fallback) {
          s.diagnostic = "mesh refinement rejected; approximate pose fallback";
        } else {
          s.diagnostic = "mesh observable refinement rejected";
          s.current_pnp_observations.push_back(std::move(result));
          return miss(s, t);
        }
      } else {
        model_pose = fit->pose;
        s.mesh_refinement_used = true;
        s.mesh_reprojection_rmse_px = fit->rmse;
      }
    }
  }
  const auto center_pose = marker_pose_to_center(model_pose, model->center_from_model_rotation,
                                                 model->center_from_model_translation_m);
  s.current_pnp_observations.push_back(std::move(result));
  if (!center_pose) {
    s.diagnostic = "invalid CENTER conversion";
    return miss(s, t);
  }
  Target next;
  next.position = R * eigen(center_pose->translation_camera_object_m) + offset;
  if (!next.position.allFinite())
    return miss(s, t);
  // 观测距离上限：超出量程的观测不进入跟踪/控制（防止远处伪灯条/场景灯带污染）。
  const double observation_range = next.position.norm();
  if (!std::isfinite(observation_range) ||
      observation_range > s.parameters.max_target_range_m) {
    s.diagnostic = "observation beyond max target range";
    return miss(s, t);
  }
  if (s.parameters.lateral_model_enabled) {
    s.lateral_history.push_back({t, next.position});
    while (s.lateral_history.size() > 240) s.lateral_history.pop_front();
    update_lateral_model(s, t, next);
  }
  {
    // 水平距离的长时平滑（alpha=0.35，约 0.15 s 时间常数）：只用于弹道解算的距离项。
    const double horizontal = std::hypot(next.position.x(), next.position.y());
    s.range_smoothed =
        s.range_smoothed > 0 ? s.range_smoothed + 0.22 * (horizontal - s.range_smoothed)
                             : horizontal;
    next.range_smoothed = s.motion_bank.configuration().smooth_range ? s.range_smoothed : 0.0;
    // 板心高度 EMA：抑制 PnP 竖直抖动对俯仰指令的放大（见 Target::height_smoothed）。
    s.height_smoothed = s.height_smoothed != 0
                            ? s.height_smoothed + 0.25 * (next.position.z() - s.height_smoothed)
                            : next.position.z();
    next.height_smoothed = s.height_smoothed;
  }
  // 灯条模型 +z 是装甲板面法线（方向量，不受正面平行假设的深度偏差影响），
  // 作为整车旋转模型的相位观测；位置用板心。
  const Eigen::Vector3d plate_normal =
      R * Eigen::Vector3d(model_pose.rotation_camera_object(0, 2),
                          model_pose.rotation_camera_object(1, 2),
                          model_pose.rotation_camera_object(2, 2));
  // ---- 整车旋转：把本帧观测匹配到预测槽位 ----
  // 匹配成功说明"只是换了一块板"，跟踪状态不需要重建：旧实现把它当成速度跳变
  // 直接 lose，旋转靶上每 0.2–0.8 s 丢 2–3 帧控制并让速度重新收敛。匹配失败
  // 时才回退原来的 innovation 判据。
  // A/B 开关（2026-12-01 起默认开；env=0 回退旧行为）：
  //   RM_ROT_VEL_BYPASS=1：旋转模型有效时，用横向槽位匹配 + last_rotation 锁存，在
  //     重捕/换板首帧也允许模型切向速度进入 velocity_valid（原先只在 s.target 存在
  //     时才能匹配槽位，重捕首帧结构性拿不到速度；槽位速度还误用了 dt=0）。
  //   RM_ROT_DEPTH_REACQ=1：深度跳变 >0.5 m 但观测与旋转模型槽位横向一致时，不再
  //     触发 innovation 重捕（单目深度噪声不应被当成目标跳变）。
  static const bool rot_velocity_bypass = [] {
    const char* value = std::getenv("RM_ROT_VEL_BYPASS");
    return value == nullptr || *value == '\0' || std::string(value) != "0";
  }();
  static const bool rot_depth_reacquire_guard = [] {
    const char* value = std::getenv("RM_ROT_DEPTH_REACQ");
    return value == nullptr || *value == '\0' || std::string(value) != "0";
  }();
  const double rotation_dt =
      s.target && s.target->rotation.valid ? steady_seconds(t) - s.target->rotation.anchor_t : 0.0;
  const int rotation_slot =
      s.target ? match_rotation_slot(s.target->rotation, next.position, rotation_dt, 0.12) : -1;
  const RotationEstimate* rotation_model_for_slot = nullptr;
  double rotation_dt_for_slot = rotation_dt;
  if (s.target && s.target->rotation.valid) {
    rotation_model_for_slot = &s.target->rotation;
  } else if (s.last_rotation.valid) {
    const double age = steady_seconds(t) - s.last_rotation.anchor_t;
    if (age >= 0.0 && age <= s.parameters.rotation.latch_s + 0.06) {
      rotation_model_for_slot = &s.last_rotation;
      rotation_dt_for_slot = age;
    }
  }
  int rotation_slot_velocity = rotation_slot;
  if (rot_velocity_bypass && rotation_slot_velocity < 0 && rotation_model_for_slot &&
      rotation_model_control_plausible(*rotation_model_for_slot) &&
      rotation_flags_motion_compatible(s)) {
    rotation_slot_velocity = match_rotation_slot_transverse(
        *rotation_model_for_slot, next.position, rotation_dt_for_slot, 0.12);
  }
  // ---- 目标位置/速度滤波（各向异性测量噪声的恒速卡尔曼）----
  // 单目深度噪声（±0.35 m）远大于横向噪声（±2 cm）：不滤波时 80 ms 差分速度会被
  // 放大成 1-3 m/s 的伪速度，0.24 s 提前量直接错 0.2-0.5 m（平移靶两次尝试相差
  // 30 个百分点的直接原因）。旋转靶的换板由整车模型接管，换板帧不走滤波器；
  // 估计器与运动模型库永远吃原始观测（否则滤波器会把相位/换板平滑坏，估计器
  // 永远无效、门控永远为假，形成死锁）。
  const Eigen::Vector3d raw_position = next.position;
  static const bool filter_enabled = [] {
    const char* value = std::getenv("RM_TARGET_FILTER");
    return value == nullptr || std::atoi(value) != 0;
  }();
  if (!filter_enabled) {
    // A/B 开关：关掉滤波器时保持旧的"原始观测 + 短窗差分速度"链路。
  } else if (rotation_slot >= 0 || s.rotation_streak > 15) {
    // 换板/旋转靶：滤波器照常吸收原始观测（保持收敛），但不改写输出状态。
    // 注意不要在这里 reset：平移靶偶发的整车估计误判会让滤波器反复重启，
    // 速度要从 0 重新收敛，提前量误差反而回来（实测平移 97% -> 64%）。
    s.target_filter.update(raw_position, steady_seconds(t));
  } else {
    s.target_filter.update(raw_position, steady_seconds(t));
    if (s.target_filter.valid()) {
      next.position = s.target_filter.position();
      next.velocity = s.target_filter.velocity();
      s.velocity_valid = next.velocity.allFinite() &&
                         next.velocity.norm() <= s.parameters.max_speed_mps;
    }
  }
  MotionObservation observation;
  observation.t = std::chrono::duration<double>(t.time_since_epoch()).count();
  // 运动模型库吃**滤波后**的位置：正弦/二次拟合对深度野值非常敏感，用原始观测
  // 时验证误差经常超过门限、模型整个不生效（平移只剩匀速外推，命中率 68%）。
  // 整车旋转估计仍然吃原始观测（见上面的 raw_position）。
  observation.position = next.position;
  observation.normal = plate_normal;
  observation.has_normal = plate_normal.allFinite() && plate_normal.norm() > 0.5;
  s.motion_bank.observe(observation);
  // 2026-12-05：记录"最近一次运动模型判定目标在平移"的时刻（正弦/二次模型有效）。
  // 下面的旋转瞄准旁路用它判断当前目标是不是平移靶：真旋转靶上运动模型为 NONE
  // （离线 2645/2647 帧），平移靶上则长期有效。
  {
    const auto motion_now = s.motion_bank.current();
    if (motion_now && motion_now->valid &&
        (motion_now->kind == MotionKind::Sinusoid ||
         motion_now->kind == MotionKind::Quadratic)) {
      s.last_translation_motion_t = steady_seconds(t);
    }
  }
  // 整车旋转估计：喂入本帧板心 + 朝外法线，得到转轴/半径/角速度/相位。
  s.rotation_estimator.observe(steady_seconds(t), raw_position, plate_normal);
  // 2026-12-05：平移靶伪旋转瞄准旁路（env RM_ROT_AIM_MOTION_GUARD=0 回退旧行为）。
  // 运动模型库最近 0.5 s 内给出正弦/二次模型 => 目标是平移靶；此时旋转估计器偶发
  // valid（鬼影法线骗过 normal-span 门）会把瞄准切成"旋转槽位"预测，实测瞄偏
  // 0.3–0.76 m 且开火门控全开（2/5 平移会话出现，单次 4–7 发全丢）。真旋转靶上该
  // 判据恒为真，因此对旋转无感。
  static const bool rot_aim_motion_guard = [] {
    const char* value = std::getenv("RM_ROT_AIM_MOTION_GUARD");
    return value == nullptr || *value == '\0' || std::string(value) != "0";
  }();
  const bool rotation_aim_allowed =
      !rot_aim_motion_guard ||
      steady_seconds(t) - s.last_translation_motion_t > 0.5;
  if (const auto estimate = s.rotation_estimator.estimate();
      estimate && estimate->valid && rotation_aim_allowed) {
    next.rotation = *estimate;
    s.last_rotation = *estimate;
    ++s.rotation_streak;
  } else if (s.last_rotation.valid && rotation_aim_allowed &&
             steady_seconds(t) - s.last_rotation.anchor_t <=
                 s.parameters.rotation.latch_s) {
    // 估计器偶发不通过：沿用最近一次有效结果（默认 250 ms = 旧行为；W5 改成
    // rotation_model.latch_ms 可配），避免链路在"模型预测"与"位置+速度"之间
    // 来回切换造成的俯仰/距离跳变。旋转靶换板/坏观测间隙 0.2–0.4 s，latch 调到
    // 450 ms 可把这段控制断点补上；相位按 ω 外推，ω 误差 0.06 rad/s 时 450 ms
    // 的板心横向误差 <1 cm。注意：latch 只在"本帧有观测但估计器没通过"时生效，
    // 真正丢目标仍走 miss()/coast 的短时外推，不会把静止/平移靶拖进整车模型。
    next.rotation = s.last_rotation;
  } else {
    // 旁路触发（平移靶）或估计器失效超时：清空锁存，避免 0.45 s 的虚假旋转
    // 通过 latch 继续喂给瞄准。真旋转靶下该分支与旧实现等价。
    s.last_rotation = RotationEstimate{};
    s.rotation_streak = 0;
  }
  // 选板迟滞：命中时刻（名义 0.22 s 后）更替一块板只接受"明显更正对"的候选。
  const int previous_slot = s.aim_slot;
  s.aim_slot = -1;
  if (next.rotation.valid) {
    const double kNominalLead = 0.22 + s.parameters.aim_slot_lookahead_s;
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    double facing_best = -2.0;
    const int best_slot = next.rotation.best_slot(kNominalLead, origin, &facing_best);
    if (previous_slot >= 0 && previous_slot < 4 &&
        next.rotation.facing(kNominalLead, previous_slot, origin) >
            facing_best - s.parameters.aim_slot_hysteresis) {
      next.preferred_slot = previous_slot;
    } else {
      next.preferred_slot = best_slot;
    }
    s.aim_slot = next.preferred_slot;
  }
  const std::optional<TargetMotion> motion = s.motion_bank.current();
  // 换板/重捕获会产生超出匀速模型的位置跳变。旧实现整帧丢弃并进入
  // TEMP_LOST（旋转靶上等于每 ~0.8s 主动丢 0.3s 控制）；这里把它作为新的
  // 观测源重新初始化跟踪，位置仍以本帧 PnP 观测为准，速度需重新收敛。
  // 注意：运动模型库不在这里清空，模型仍可用最近 1.6 s 的观测（含换板前的
  // 那段）继续拟合；只有在长时间丢失/异常输入处才 reset。
  if (s.phase != TrackPhase::Lost && s.target) {
    const double dt = seconds(t, s.last_seen);
    const Eigen::Vector3d delta = next.position - s.target->position;
    const Eigen::Vector3d previous = s.target->position;
    const double range = previous.norm();
    const Eigen::Vector3d los = range > 1e-6 ? previous / range : Eigen::Vector3d(1, 0, 0);
    const double along = std::abs(delta.dot(los));
    const double across = (delta - delta.dot(los) * los).norm();
    // innovation 判据按"垂直视线方向"与"沿视线方向"分开：单目 PnP 的距离噪声
    // ±0.35 m（逐帧可达 0.2 m）几乎全在沿视线方向，用三维跳变做判据会让平移靶
    // 每秒误判 2 次重捕、把正弦运动模型窗反复清零（模型可用率只有 40%，提前量
    // 退回 80 ms 差分速度）。横向跳变超过"速度上限×dt"或沿视线 >0.5 m 才重捕。
    const bool depth_jump =
        along > 0.5 && !(rot_depth_reacquire_guard && rotation_slot_velocity >= 0 &&
                         rotation_model_for_slot &&
                         rotation_model_control_plausible(*rotation_model_for_slot) &&
                         rotation_flags_motion_compatible(s));
    const bool transverse_jump =
        rotation_slot < 0 && rotation_slot_velocity < 0 && dt > 1e-5 &&
        across / dt > s.parameters.max_speed_mps;
    if (dt <= 1e-5 || depth_jump || transverse_jump) {
      lose(s);
      s.reacquired_this_frame = true;
      reacquire_reason = "innovation";
    }
  }
  const bool acquiring = s.phase == TrackPhase::Lost;
  if (acquiring) {
    s.history.clear();
    s.confirmations = 0;
    s.velocity_valid = false;
    ++s.generation;
  }
  s.history.push_back({t, next.position});
  while (s.history.size() > 2 && seconds(t, s.history[1].time) > s.parameters.velocity_window_s)
    s.history.pop_front();
  // 短窗拟合 p(t)=a+v*t，降低 PnP 抖动对速度的影响；两点时即差分。
  s.velocity_valid = false;
  // 至少 3 个样本 / 30 ms 才认为差分速度可用：刚重捕时两点差分（17 ms 间隔）
  // 会被角点噪声放大到 3–4 m/s，直接进命中提前量会让云台甩出 ±0.2 rad。
  if (s.history.size() >= 3 && seconds(t, s.history.front().time) >= 0.03) {
    double mean_t = 0;
    Eigen::Vector3d mean_p = Eigen::Vector3d::Zero();
    for (auto& x : s.history) {
      mean_t += seconds(x.time, t);
      mean_p += x.position;
    }
    mean_t /= s.history.size();
    mean_p /= s.history.size();
    double den = 0;
    Eigen::Vector3d num = Eigen::Vector3d::Zero();
    for (auto& x : s.history) {
      double d = seconds(x.time, t) - mean_t;
      den += d * d;
      num += d * (x.position - mean_p);
    }
    if (den > 1e-10) {
      next.velocity = num / den;
      s.velocity_valid =
          next.velocity.allFinite() && next.velocity.norm() <= s.parameters.max_speed_mps;
    }
    if (!s.velocity_valid)
      next.velocity.setZero();
  }
  // 旋转模型匹配成功时用模型的切向速度：换板瞬间 history 里是另一块板的历史，
  // 短窗差分不可信，而圆周运动的切向速度在任何相位都准确。
  // 注意：这里刻意不要求 s.target 存在——重捕首帧 lose() 刚把 target 清掉，而整车
  // 估计（last_rotation 锁存）仍然有效；用模型的切向速度可以让重捕首帧立刻恢复
  // 速度→开火资格，实测旋转靶每次重捕因此少丢 1–2 帧控制（reacquired 45–63 次/20 s）。
  const int slot_for_velocity = rot_velocity_bypass ? rotation_slot_velocity : rotation_slot;
  const RotationEstimate* rotation_for_velocity = nullptr;
  double velocity_dt = rotation_dt;
  if (slot_for_velocity >= 0) {
    if (rot_velocity_bypass && rotation_model_for_slot &&
        rotation_model_control_plausible(*rotation_model_for_slot) &&
        rotation_flags_motion_compatible(s)) {
      rotation_for_velocity = rotation_model_for_slot;
      velocity_dt = rotation_dt_for_slot;
    } else if (s.target && s.target->rotation.valid) {
      rotation_for_velocity = &s.target->rotation;
    } else if (s.last_rotation.valid) {
      rotation_for_velocity = &s.last_rotation;
    }
  }
  if (rotation_for_velocity) {
    const Eigen::Vector3d model_velocity =
        rotation_for_velocity->slot_velocity(velocity_dt, slot_for_velocity);
    if (model_velocity.allFinite() && model_velocity.norm() <= s.parameters.max_speed_mps) {
      next.velocity = model_velocity;
      s.velocity_valid = true;
    }
  }
  // 运动模型可用时用模型的瞬时速度替代短窗差分：换板后短窗只有 1–2 个样本，
  // 差分速度不可信；模型速度让跟随与开火在换板瞬间保持连续。
  // 运动模型只用于"命中时刻预测"，不改动状态机的速度估计与开火门控：
  // 实测把模型速度接进 velocity_valid 会在换板帧抢射，旋转靶命中率反而下降。
  if (motion && motion->valid) next.motion = *motion;
  ++s.confirmations;
  // 负结果：曾把"整车模型匹配时确认帧数减到 1"（想省掉重捕后的一帧控制），
  // 旋转靶 57.3% / DPS 40.9 对比默认 58.0% / DPS 40.7——没有可复现收益，已回退。
  s.phase =
      s.confirmations >= s.parameters.confirm_frames ? TrackPhase::Tracking : TrackPhase::Detecting;
  // 预测可信度门控：刚重捕/刚进入 TRACKING/速度无效时，短窗速度估计噪声大，
  // 先把可用帧计数清零；开火由上层按 fire_stable_frames 再做一次门控。
  if (s.reacquired_this_frame || !s.velocity_valid || s.phase != TrackPhase::Tracking)
    s.stable_frames = 0;
  else
    ++s.stable_frames;
  s.target = next;
  s.last_seen = t;
  s.selected = *chosen;
  s.center_pose_camera = center_pose;
  s.model_pose_camera = model_pose;
  s.reference_from_camera = R;
  s.camera_origin_reference = offset;
  s.observed = true;
  const std::string fit_diagnostic =
      s.mesh_refinement_used ? "PnP + statistical mesh observable fit; mounting assumed"
                             : "approximate lightbar model; planar alternatives retained";
  s.diagnostic = reacquire_reason ? ("reacquire:" + std::string(reacquire_reason) + "; " + fit_diagnostic)
                                  : fit_diagnostic;
  return s.phase == TrackPhase::Tracking ? std::optional<Target>(next) : std::nullopt;
}

std::optional<Eigen::Vector3d> predict_target(const TrackingState& s, double horizon_ms) {
  if (!std::isfinite(horizon_ms) || horizon_ms < 0 || horizon_ms > 5000 || !s.observed ||
      !s.target || !s.selected || !s.velocity_valid || s.phase != TrackPhase::Tracking)
    return std::nullopt;
  if (s.target->motion.valid) return s.target->motion.position_at(horizon_ms / 1000.0);
  return s.target->position + s.target->velocity * (horizon_ms / 1000.0);
}
std::vector<cv::Point2d> project_prediction(const TrackingState& s, const CameraCalibration& c,
                                            double horizon_ms) {
  const auto pred = predict_target(s, horizon_ms);
  if (!pred || !s.selected || !s.model_pose_camera || !s.center_pose_camera)
    return {};
  const auto& model = s.parameters.models[s.selected->large_armor ? 1 : 0];
  if (!model)
    return {};
  const Eigen::Vector3d delta = s.reference_from_camera.transpose() * (*pred - s.target->position);
  const cv::Vec3d tv = s.model_pose_camera->translation_camera_object_m + cvvec(delta);
  std::vector<cv::Point3d> points;
  for (auto& p : model->prototype.points) {
    const auto pc = s.model_pose_camera->rotation_camera_object *
                        cv::Vec3d(p.object_point_m.x, p.object_point_m.y, p.object_point_m.z) +
                    tv;
    if (pc[2] <= 0)
      return {};
    points.push_back(p.object_point_m);
  }
  cv::Vec3d rv;
  cv::Rodrigues(s.model_pose_camera->rotation_camera_object, rv);
  std::vector<cv::Point2d> uv;
  cv::projectPoints(points, rv, tv, c.matrix, c.distortion, uv);
  return uv;
}
}  // namespace training
