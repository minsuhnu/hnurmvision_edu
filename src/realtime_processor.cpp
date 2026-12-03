#include <algorithm>
#include <cmath>
#include "realtime_processor.hpp"
#include "hybrid_classifier.hpp"
#include "nn_proposal.hpp"
#include "rotation_model.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <utility>
#include <cstdlib>
#include <fstream>
#include <iomanip>

namespace training {
namespace {
TrackingState realtime_tracking_state() {
  auto state =
      load_tracking_state(std::getenv("RM_TRACKING_CONFIG") ? std::getenv("RM_TRACKING_CONFIG")
                                                            : "configs/lesson04.yaml");
  const std::string backend = std::getenv("RM_DETECTOR") ? std::getenv("RM_DETECTOR") : "opencv";
  // Hybrid 沿用灯条几何；纯 Pose 关键点尚未与该网格模型建立对应。
  if (backend != "opencv" && backend != "hybrid")
    state.parameters.models = {};
  return state;
}
}  // namespace
RealtimeProcessor::RealtimeProcessor(CameraCalibration calibration)
    : calibration_(std::move(calibration)),
      tracking_(realtime_tracking_state()),
      thread_(&RealtimeProcessor::run, this) {}
RealtimeProcessor::~RealtimeProcessor() {
  stop();
}

void RealtimeProcessor::submit(std::uint64_t sequence, const SensorData& input) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_)
    return;
  if (pending_)
    ++overwritten_;
  pending_ = Job{sequence, input};  // 图像共享只读像素，任务持有引用。
  in_flight_ = true;                // submit→结果完成之间 wait_latest 才需要阻塞。
  ready_.notify_one();
}

void RealtimeProcessor::set_resolution(unsigned width, unsigned height) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (width == 0 || height == 0) return;
  calibration_.width = width;
  calibration_.height = height;
}

std::shared_ptr<const ProcessedFrame> RealtimeProcessor::latest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return completed_;
}

// W3：完成驱动的发布等待。主循环在 submit 之后调用它，处理器线程一算完就唤醒，
// 把"解算完成→发布"的额外等待从"最多一整帧（read() 的 10 ms 超时/下一帧 16.7 ms）"
// 降到条件变量唤醒（µs 级）。没有在途任务时立即返回，避免主循环空等。
std::shared_ptr<const ProcessedFrame> RealtimeProcessor::wait_latest(
    std::uint64_t known_sequence, std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(mutex_);
  const auto ready = [&] {
    return stopping_ || (completed_ && completed_->sequence != known_sequence) || !in_flight_;
  };
  if (!ready() && timeout.count() > 0)
    completed_cv_.wait_for(lock, timeout, ready);
  if (stopping_)
    return nullptr;
  if (completed_ && completed_->sequence != known_sequence)
    return completed_;
  return nullptr;
}

std::uint64_t RealtimeProcessor::overwritten() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return overwritten_;
}

void RealtimeProcessor::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
    pending_.reset();
  }
  ready_.notify_one();
  completed_cv_.notify_all();
  if (thread_.joinable())
    thread_.join();
  // 异步 NN 分类 worker 也在这里正常关停（join）。主进程退出前由处理器析构保证，
  // 不依赖静态析构顺序；socket 卡在 2 s 超时时最多多等一次推理。
  // 只在 hybrid 模式下调用：opencv/pose 路径不构造该单例、行为零改动。
  const char* backend = std::getenv("RM_DETECTOR");
  if (backend != nullptr && std::string(backend) == "hybrid") hybrid_classifier_shutdown();
}

void RealtimeProcessor::run() {
  std::ofstream aim_log;
  if (const char* path = std::getenv("RM_AIM_LOG")) {
    aim_log.open(path, std::ios::app);
    aim_log << std::setprecision(12);
  }
  // hybrid 模式下 aim 日志标注"编号来源"（cache=TTL 缓存回填，pending=本帧已投递后台）。
  const bool hybrid_backend = [] {
    const char* value = std::getenv("RM_DETECTOR");
    return value != nullptr && std::string(value) == "hybrid";
  }();
  while (true) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      ready_.wait(lock, [&] { return stopping_ || pending_.has_value(); });
      if (stopping_)
        return;
      job = std::move(*pending_);
      pending_.reset();
      in_flight_ = true;  // 从"提交"到"结果完成"都算在途（含本帧处理期间）。
    }
    auto result = std::make_shared<ProcessedFrame>();
    result->sequence = job.sequence;
    result->input = std::move(job.input);
    const auto started = Clock::now();
    CameraCalibration calibration;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      calibration = calibration_;
    }
    try {
      // 粘连灯条再分割只在旋转靶（整车模型有效）上启用：静止/平移靶的正面板不会
      // 产生"两条灯条被辉光粘住"的块，开启反而可能在侧面板上引入伪灯条。
      training::set_rotation_split_hint(tracking_.target && tracking_.target->rotation.valid);
      // 全局最优配对只在旋转帧启用（闭环 A/B：旋转 Δbest +8.01 / Δmean +9.58，
      // 命中率 90.44%→99.04%、std 4.18→2.04；远静止在噪声内/略负）。静止与平移帧
      // hint=false → 完全走旧的贪心配对代码（结构性无回归）。用 0.5 s latch 覆盖
      // 换板瞬间 rotation.valid 短暂为 false 的帧。
      bool global_pairing_hint = tracking_.target && tracking_.target->rotation.valid;
      if (!global_pairing_hint && tracking_.last_rotation.valid) {
        const double now_s = std::chrono::duration<double>(
                                 result->input.timestamp.time_since_epoch()).count();
        global_pairing_hint = now_s - tracking_.last_rotation.anchor_t <= 0.5;
      }
      training::set_global_pairing_hint(global_pairing_hint);
      result->armors = lesson03_detection(result->input.image);
      // ROI 低阈值兜底：严格检测整帧为空时（旋转靶 ~45° 相位外圈灯条过不了阈值），
      // 只在上一帧锁定板周围的小窗口里重检一次。两个限制都是必要的：
      //   1) 窗口限制 —— 全局低阈值兜底会把场地虚线/灯带配成 0.5 m 外的伪装甲
      //      （平移最好值 86.8%→66.2%）；
      //   2) 只在"即将丢跟踪"时兜底 —— 50 ms 以内的漏检本来就该 coast（运动模型
      //      外推比 6 m 小板上低阈值检出的噪声更可靠），否则远静止靶会被 ROI 的低
      //      阈值角点拖出 ±8 cm 的竖直抖动。
      const bool recovery_needed =
          tracking_.last_seen == TimePoint{} || tracking_.phase != TrackPhase::Tracking ||
          std::chrono::duration<double>(result->input.timestamp - tracking_.last_seen).count() >
              0.035;
      // 远距离（>5 m）额外允许"整帧低阈值兜底"：6 m 小板的灯条只有 1 px 宽、
      // 严格阈值下面积 < 8，detect_opencv 的全局兜底要等连续 12 帧空检才触发，
      // 期间只能 coast。近/中距离（<=5 m）不允许整帧兜底——实测会把场地虚线配成
      // 0.5 m 外的伪装甲。
      double tracked_range = 0.0;
      if (tracking_.target) tracked_range = tracking_.target->position.norm();
      // ROI 兜底只在近/中距离（<=5 m）用。6 m 远静止靶实测：ROI 兜底的低阈值角点把
      // 俯仰抖动抬到 ±0.02 rad（can_fire 98.5%→43.8%），关掉兜底后远靶回到基线；
      // 而 4.5 m 旋转靶离不开它（整帧空检 35%→0.15%）。远距离交给 coast 与
      // detect_opencv 内部的全局低阈值兜底。
      const bool roi_recovery_allowed = tracked_range > 0.0 && tracked_range <= 5.0;
      // 兜底触发条件：严格检测为空 + 已锁定 + 距离 <=5 m + 距上次成功 >35 ms（或不在
      // TRACKING）。实测"当帧就兜底"能把旋转靶空检率 19%->12%，但多出来的低阈值
      // 观测会让开火门控更难过（射击数 147->134、DPS 41.2->40.7），已回退。
      if (result->armors.empty() && tracking_.selected && roi_recovery_allowed &&
          recovery_needed && tracking_.phase != TrackPhase::Lost) {
        const auto& corners = tracking_.selected->corners;
        cv::Rect box = cv::boundingRect(std::vector<cv::Point2f>(corners.begin(), corners.end()));
        const int margin = std::max(28, box.width / 2);
        box.x -= margin;
        box.y -= margin;
        box.width += 2 * margin;
        box.height += 2 * margin;
        result->armors = lesson03_detection_roi(result->input.image, box, 40.0);
        result->roi_recovery = !result->armors.empty();
      }
      // 旋转 Lost/空检 ROI 恢复（2026-12-01 起默认开；RM_ROI_LOST=0 回退）：当整车旋转模型
      // 仍在 latch 有效期内时，用模型预测的"最正对槽位"在图像中的位置做小 ROI
      // 低阈值重检，解决两类控制断点：(a) 真板掉检使检测只剩远处伪板（armors
      // 非空但关联失败→lose），(b) 已 Lost 后 selected 为空、原 ROI 兜底被
      // "tracking_.selected && phase != Lost" 双重挡住。只在旋转模型锁存有效时
      // 触发，静止/平移结构性不进入；ROI 为空时保留原检测结果。
      static const bool roi_lost_recovery = [] {
        const char* value = std::getenv("RM_ROI_LOST");
        return value == nullptr || *value == '\0' || std::string(value) != "0";
      }();
      const bool roi_lost_needed = result->armors.empty() || tracking_.phase == TrackPhase::Lost ||
                                   !tracking_.selected;
      const bool rotation_latch_plausible =
          tracking_.last_rotation.valid &&
          std::abs(tracking_.last_rotation.omega) >= 1.2 &&
          tracking_.last_rotation.center.norm() > 2.0 &&
          tracking_.last_rotation.center.norm() < 5.6 &&
          tracking_.last_rotation.samples >= 20;
      if (roi_lost_recovery && roi_lost_needed && rotation_latch_plausible &&
          tracking_.last_rotation.anchor_t > 0.0) {
        const double now_s = std::chrono::duration<double>(
                                 result->input.timestamp.time_since_epoch()).count();
        const double dt_slot = now_s - tracking_.last_rotation.anchor_t;
        if (dt_slot >= -0.05 && dt_slot <= tracking_.parameters.rotation.latch_s) {
          const Eigen::Matrix3d R_gim = result->input.imu_q.normalized().toRotationMatrix() *
                                        calibration.camera_to_gimbal;
          const Eigen::Vector3d offset_gim =
              result->input.imu_q.normalized() * calibration.camera_to_gimbal_translation;
          const double focal = calibration.matrix.at<double>(0, 0);
          const double target_range = std::max(0.5, tracking_.last_rotation.center.norm());
          const double plate_px = focal * 0.126 / target_range;
          const int half = static_cast<int>(std::clamp(plate_px * 2.0, 48.0, 160.0));
          int best_slot = -1;
          double best_facing = -2.0;
          cv::Point2f best_px;
          for (int slot = 0; slot < 4; ++slot) {
            const double facing =
                tracking_.last_rotation.facing(dt_slot + 0.2, slot, Eigen::Vector3d::Zero());
            if (!std::isfinite(facing) || facing <= best_facing) continue;
            const Eigen::Vector3d center_gim = tracking_.last_rotation.slot_center(dt_slot, slot);
            if (!center_gim.allFinite()) continue;
            const Eigen::Vector3d pc = R_gim.transpose() * (center_gim - offset_gim);
            if (!(pc.z() > 0.3) || !pc.allFinite()) continue;
            std::vector<cv::Point2d> uv;
            cv::projectPoints(std::vector<cv::Point3d>{{pc.x(), pc.y(), pc.z()}}, cv::Vec3d{},
                              cv::Vec3d{}, calibration.matrix, calibration.distortion, uv);
            if (!std::isfinite(uv[0].x) || !std::isfinite(uv[0].y)) continue;
            best_slot = slot;
            best_facing = facing;
            best_px = cv::Point2f(uv[0]);
          }
          if (best_slot >= 0) {
            cv::Rect box(cvRound(best_px.x) - half, cvRound(best_px.y) - half, 2 * half, 2 * half);
            box &= cv::Rect(0, 0, result->input.image.cols, result->input.image.rows);
            if (box.width >= 24 && box.height >= 24) {
              auto recovered = lesson03_detection_roi(result->input.image, {box}, 40.0);
              if (!recovered.empty()) {
                result->armors = std::move(recovered);
                result->roi_recovery = true;
              }
            }
          }
        }
      }
      // 神经网络全帧兜底（模型2 的控制链路入口，默认开）。
      // 触发条件（结构性约束，保证非旋转场景零行为变化）：
      //   1) 几何检测整帧为空；2) 已有跟踪的整车旋转模型连续有效（rotation_streak>=5）；
      //   3) 配了 pose 后端（只有 hybrid 线满足）。
      // 关键教训：早期版本对"任意丢检帧"都跑全帧网络，网络在静止/平移靶上会额外检出
      // 侧板/背景，喂给旋转估计器后伪造出圆周运动 → 假 rotation_used 与跟踪反复重捕
      // （hybrid 远静止 generation 95 次、命中率 38%）。现改为：只接受落在"整车模型
      // 预测槽位"像素门内的网络检测（全帧模式）或直接以槽位 ROI 检测（ROI 模式），
      // 网络观测不可能再喂出伪旋转模型。
      static const bool nn_fallback_enabled = [] {
        const char* value = std::getenv("RM_NN_FALLBACK");
        return value == nullptr || std::string(value) != "0";
      }();
      static const bool nn_fallback_roi = [] {
        const char* value = std::getenv("RM_NN_FALLBACK_MODE");
        return value != nullptr && std::string(value) == "roi";
      }();
      const bool nn_gap_candidate =
          result->armors.empty() && tracking_.target && tracking_.target->rotation.valid &&
          tracking_.rotation_streak >= 5 && tracking_.phase != TrackPhase::Lost &&
          nn_pose_available();
      if (nn_fallback_enabled && nn_gap_candidate) {
        const RotationEstimate& rotation = tracking_.target->rotation;
        const double now_s = std::chrono::duration<double>(
                                 result->input.timestamp.time_since_epoch()).count();
        const double dt_slot = now_s - rotation.anchor_t;
        if (std::isfinite(dt_slot) && dt_slot >= -0.05 && dt_slot <= 0.5) {
          const Eigen::Matrix3d R_gim = result->input.imu_q.normalized().toRotationMatrix() *
                                        calibration.camera_to_gimbal;
          const Eigen::Vector3d offset_gim =
              result->input.imu_q.normalized() * calibration.camera_to_gimbal_translation;
          const double focal = calibration.matrix.at<double>(0, 0);
          const double target_range = std::max(0.5, tracking_.target->position.norm());
          const double plate_px = focal * 0.126 / target_range;
          const int half = static_cast<int>(std::clamp(plate_px * 2.0, 48.0, 160.0));
          std::vector<std::pair<double, cv::Point2f>> predicted_px;
          for (int slot = 0; slot < 4; ++slot) {
            const Eigen::Vector3d center_gim = rotation.slot_center(dt_slot, slot);
            if (!center_gim.allFinite()) continue;
            const double facing = rotation.facing(dt_slot + 0.2, slot, Eigen::Vector3d::Zero());
            if (!std::isfinite(facing) || facing < -0.3) continue;
            const Eigen::Vector3d pc = R_gim.transpose() * (center_gim - offset_gim);
            if (!(pc.z() > 0.3) || !pc.allFinite()) continue;
            std::vector<cv::Point2d> uv;
            cv::projectPoints(std::vector<cv::Point3d>{{pc.x(), pc.y(), pc.z()}}, cv::Vec3d{},
                              cv::Vec3d{}, calibration.matrix, calibration.distortion, uv);
            if (!std::isfinite(uv[0].x) || !std::isfinite(uv[0].y)) continue;
            predicted_px.emplace_back(facing, cv::Point2f(uv[0]));
          }
          if (!predicted_px.empty()) {
            std::vector<cv::Rect> rois;
            if (nn_fallback_roi) {
              std::sort(predicted_px.begin(), predicted_px.end(),
                        [](const auto& a, const auto& b) { return a.first > b.first; });
              for (std::size_t k = 0; k < predicted_px.size() && k < 2; ++k)
                rois.emplace_back(cv::Rect(cvRound(predicted_px[k].second.x) - half,
                                           cvRound(predicted_px[k].second.y) - half,
                                           2 * half, 2 * half));
            } else {
              rois.emplace_back(cv::Rect(0, 0, result->input.image.cols, result->input.image.rows));
            }
            std::vector<Armor> detected =
                detect_pose_roi(result->input.image, rois, NnProposalOptions{});
            // 全帧模式：只保留落在"预测槽位"像素门内的检测（门 = 2.5 板宽，夹 40–120 px）。
            const double gate_px = std::clamp(plate_px * 2.5, 40.0, 120.0);
            std::vector<Armor> gated;
            for (const auto& armor : detected) {
              const cv::Point2f c =
                  (armor.corners[0] + armor.corners[1] + armor.corners[2] + armor.corners[3]) *
                  0.25f;
              double best = std::numeric_limits<double>::infinity();
              for (const auto& predicted : predicted_px)
                best = std::min(best, cv::norm(c - predicted.second));
              if (best <= gate_px) gated.push_back(armor);
            }
            result->armors = std::move(gated);
            result->nn_fallback = !result->armors.empty();
          }
        }
      }
      const auto target = lesson04_tracking(result->armors, result->input.timestamp,
                                            result->input.imu_q, calibration, tracking_);
      result->tracking = tracking_;
      if (target && tracking_.observed && tracking_.velocity_valid) {
        result->command = lesson05_aiming(*target, result->input.timestamp,
                                          result->input.bullet_speed,
                                          tracking_.parameters.aim_lead_s,
                                          tracking_.parameters.aim_vertical_bias_m,
                                          tracking_.parameters.aim_lead_bias_s);
        // 指令低通：让云台停在可复现的角度上，"到位"门控才能稳定放行。速度决定强度：
        //   |v| < 0.15 m/s（静止/近静止靶）→ α=0.30，把 PnP 横向噪声引起的
        //     yaw 抖动（实测 0.017 rad，3 m 上 5 cm）压进 0.016 rad 门控容差；
        //   运动目标 → yaw 用 α=0.85（≈3 ms 滞后），不在提前量上引入可观的误差；
        //   pitch 始终 α=0.30（弹道俯仰的真实变化远慢于噪声）。
        if (result->command.control) {
          const double speed = target->velocity.norm();
          const double yaw_alpha = speed < 0.15 ? 0.30 : 0.85;
          if (!cmd_valid_) {
            cmd_yaw_ = result->command.yaw;
            cmd_pitch_ = result->command.pitch;
            cmd_valid_ = true;
          } else {
            const double yaw_delta = std::remainder(result->command.yaw - cmd_yaw_, 2 * kPi);
            cmd_yaw_ += yaw_alpha * yaw_delta;
            cmd_pitch_ += 0.30 * (result->command.pitch - cmd_pitch_);
          }
          result->command.yaw = cmd_yaw_;
          result->command.pitch = cmd_pitch_;
        } else {
          cmd_valid_ = false;
        }
        // 预测质量门控：换板/重捕后的最初几帧短窗速度噪声大，抢射会明显拉低命中；
        // 连续可用观测达到 fire_stable_frames 后才请求开火（云台照常跟随）。
        // 旋转靶再叠一层"命中时刻朝向"门控：只对届时真正朝向己方的板开火，
        // 避免把子弹打在侧向/背向板上（仿真器把背向命中判成车身命中=不记伤）。
        result->command.shoot =
            result->command.control &&
            tracking_.stable_frames >= tracking_.parameters.fire_stable_frames &&
            result->command.impact_facing >= tracking_.parameters.fire_min_facing;
      }
    } catch (const std::exception& error) {
      result->error = error.what();
      result->armors.clear();
      result->command = {};
    }
    const auto processed_at = Clock::now();
    result->processing_ms = std::chrono::duration<double, std::milli>(processed_at - started).count();
    result->processed_at = processed_at;
    if (aim_log.is_open()) {
      const auto& s = result->tracking;
      const double now_s = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
      const double age_ms = std::chrono::duration<double,std::milli>(Clock::now()-result->input.timestamp).count();
      aim_log << "{\"t\":" << now_s
              << ",\"capture_t\":" << (now_s - age_ms / 1000.0)
              << ",\"ros_stamp_ns\":" << result->input.ros_stamp_ns
              << ",\"frame\":" << result->sequence << ",\"processing_ms\":" << result->processing_ms
              << ",\"age_ms\":" << age_ms
              << ",\"detections\":" << result->armors.size()
              << ",\"roi_recovery\":" << result->roi_recovery
              << ",\"phase\":\"" << track_phase_name(s.phase) << '"'
              << ",\"confirmations\":" << s.confirmations
              << ",\"reacquired\":" << s.reacquired_this_frame
              << ",\"stable_frames\":" << s.stable_frames
              << ",\"generation\":" << s.generation
              << ",\"observed\":" << s.observed << ",\"velocity_valid\":" << s.velocity_valid
              << ",\"control\":" << result->command.control << ",\"shoot_request\":" << result->command.shoot
              << ",\"yaw\":" << result->command.yaw << ",\"pitch\":" << result->command.pitch
              << ",\"target_distance\":" << result->command.target_distance
              << ",\"impact_facing\":" << result->command.impact_facing
              << ",\"rotation_used\":" << result->command.rotation_model_used
              << ",\"rotation\":\"" << tracking_.rotation_estimator.debug_string() << '"'
              << ",\"diagnostic\":\"" << s.diagnostic << '"'
              << ",\"bank\":\"" << s.motion_bank.debug_string() << '"';
      const auto& q = result->input.imu_q.coeffs();
      aim_log << ",\"imu\":[" << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ']';
      if (s.target) {
        const auto& p=s.target->position; const auto& v=s.target->velocity;
        aim_log << ",\"lateral_valid\":" << s.target->lateral_valid
                << ",\"lateral_omega\":" << s.target->lateral_omega
                << ",\"lateral_amp\":" << std::hypot(s.target->lateral_a, s.target->lateral_b)
                << ",\"position\":[" << p.x() << ',' << p.y() << ',' << p.z()
                << "],\"velocity\":[" << v.x() << ',' << v.y() << ',' << v.z() << ']';
        const auto& m = s.target->motion;
        aim_log << ",\"motion\":\"" << (m.valid ? motion_kind_name(m.kind) : "NONE") << '"';
        if (m.valid) {
          const auto predicted = m.position_at(0.20);
          aim_log << ",\"motion_confidence\":" << m.confidence
                  << ",\"predicted_200ms\":[" << predicted.x() << ',' << predicted.y() << ','
                  << predicted.z() << ']';
          if (m.kind == MotionKind::Sinusoid) aim_log << ",\"motion_omega\":" << m.omega;
          if (m.kind == MotionKind::Turret)
            aim_log << ",\"turn_rate\":" << m.turn_rate << ",\"radius\":" << m.radius
                    << ",\"slot\":" << m.slot;
        }
      }
      if (s.selected) {
        aim_log << ",\"corners\":[";
        for (int k = 0; k < 4; ++k)
          aim_log << (k ? "," : "") << '[' << s.selected->corners[k].x << ',' << s.selected->corners[k].y << ']';
        aim_log << ']';
      }
      if (s.model_pose_camera && s.phase != TrackPhase::Lost) {
        // 模型（灯条平面）坐标系的 +z 是装甲板外法线；CENTER 系 z 轴不是法线。
        const Eigen::Vector3d normal =
            s.reference_from_camera *
            Eigen::Vector3d(s.model_pose_camera->rotation_camera_object(0, 2),
                            s.model_pose_camera->rotation_camera_object(1, 2),
                            s.model_pose_camera->rotation_camera_object(2, 2));
        const auto& t = s.center_pose_camera->translation_camera_object_m;
        aim_log << ",\"plate_normal\":[" << normal.x() << ',' << normal.y() << ',' << normal.z()
                << "],\"plate_t_camera\":[" << t[0] << ',' << t[1] << ',' << t[2] << ']';
      }
      if (hybrid_backend) {
        // 编号/置信度在控制链路无消费者，只用于预览/日志/证据；这里给出本帧编号来源：
        //   src=cache    → 本帧有候选命中 verified 缓存并回填编号（可能滞后 1-2 帧）
        //   src=pending  → 本帧只投递给后台 worker，编号尚未就绪（class=-1）
        //   src=none     → 无候选需要/能够分类
        const HybridStats hybrid = hybrid_classifier_stats();
        const char* hybrid_source =
            hybrid.cache_verified > 0 ? "cache" : (hybrid.submitted > 0 ? "pending" : "none");
        aim_log << ",\"hybrid\":{\"async\":" << hybrid.async
                << ",\"cv\":" << hybrid.cache_verified
                << ",\"cr\":" << hybrid.cache_rejected
                << ",\"submit\":" << hybrid.submitted
                << ",\"skip\":" << hybrid.skipped
                << ",\"src\":\"" << hybrid_source << '\"'
                << ",\"nn_done\":" << hybrid.worker_done
                << ",\"nn_ver\":" << hybrid.worker_verified
                << ",\"nn_drop\":" << hybrid.worker_dropped
                << ",\"nn_err\":" << hybrid.worker_errors
                << ",\"nn_ms\":" << hybrid.last_nn_ms << '}';
      }
      aim_log << "}\n";
      if (result->sequence % 100 == 0) aim_log.flush();
    }
    result->completed_at = Clock::now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      completed_ = std::move(result);
      // 若主循环在处理期间又提交了新帧，保持 in_flight_=true（还有活要干），
      // 否则清除，让 wait_latest 在没有在途任务时立即返回。
      in_flight_ = pending_.has_value();
    }
    completed_cv_.notify_all();
  }
}
}  // namespace training
