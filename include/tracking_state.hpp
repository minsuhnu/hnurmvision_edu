#pragma once

#include "motion_predictor.hpp"
#include "target_filter.hpp"
#include "types.hpp"

#include <array>
#include <cstddef>
#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace training {

// X_camera = R_camera_object * X_object + t_camera_object。
// 物点和平移用米，像素点使用原图坐标；IPPE 要求物点共面。
enum class PnpInputSource {
  Unverified,
  OracleProjected,
  VerifiedPhysicalKeypoints,
  ApproximateLightbarEndpoints
};
enum class PnpModelSize { Unknown, Small, Large };
enum class PnpLengthUnit { Unknown, Metres };
enum class PnpImageUnit { Unknown, Pixels };
enum class PnpAmbiguity {
  NotAvailable,
  OneNumericallyUsableCandidate,
  NumericallyNearIdentical,
  MultipleUnresolved
};

struct PnpCorrespondence {
  cv::Point3d object_point_m{};
  cv::Point2d image_point_px{};
  int feature_id = -1;  // 模型点编号；近似模型使用虚拟端点编号。
};

struct PnpOptions {
  // 像素 RMSE 上限；不设置时只计算残差。
  std::optional<double> max_reprojection_rmse_px;
  // 额外把 SOLVEPNP_ITERATIVE 的解并入候选集（默认关，行为与旧实现一致）。
  // 蒙特卡洛实验（experiments/pose_compare）显示：距离精度 IPPE/迭代法等价，
  // 差距在斜视板 yaw 的二义性，需要"并集 + 时序支解累积"才能压下来。
  bool include_iterative = false;
};

struct PnpInput {
  std::array<PnpCorrespondence, 4> points{};
  PnpInputSource source = PnpInputSource::Unverified;
  PnpModelSize model_size = PnpModelSize::Unknown;
  PnpLengthUnit object_length_unit = PnpLengthUnit::Unknown;
  PnpImageUnit image_unit = PnpImageUnit::Unknown;
  std::string model_name;
  std::string model_version;
  std::string asset_sha256;
  std::string object_frame;
  TimePoint timestamp{};
  // 固定物点与像素点的对应关系已确认。
  bool correspondence_verified = false;
  // 灯条轮廓端点采用近似模型，与固定物点对应分开记录。
  bool approximate_pairing_declared = false;
};

struct PnpCandidate {
  int solver_index = -1;
  cv::Vec3d rvec_camera{};
  cv::Vec3d tvec_camera_m{};
  cv::Matx33d rotation_camera_object = cv::Matx33d::eye();
  bool finite = false;
  bool positive_depth = false;
  bool reprojection_computed = false;
  bool fit_quality_assessed = false;
  bool passes_caller_reprojection_limit = false;
  std::array<cv::Point2d, 4> reprojection_residuals_px{};
  double reprojection_rmse_px = std::numeric_limits<double>::quiet_NaN();
  std::string rejection_reason;
};

struct PnpResult {
  PnpInput input;
  bool geometry_checked = false;
  bool solver_completed = false;
  bool numerical_candidate_available = false;
  bool fit_quality_assessed = false;
  bool candidate_passes_caller_reprojection_limit = false;
  std::optional<double> applied_reprojection_limit_px;
  std::string fit_quality_reason;
  // 独立真值实验的验证状态；求解器不会仅凭残差设置此值。
  bool physical_accuracy_verified = false;
  int solver_reported_count = 0;
  std::vector<PnpCandidate> candidates;
  PnpAmbiguity ambiguity = PnpAmbiguity::NotAvailable;
  std::optional<double> rotation_difference_rad;
  std::optional<double> translation_difference_m;
  std::optional<double> reprojection_rmse_difference_px;
  std::string error;
};

// PnP 支解（IPPE 双解的镜像二义性）的时序状态：两条参考姿态 + 泄漏积分证据。
// 单帧证据只有 ~60–90% 正确，多帧累积后错误率指数下降（见 experiments/pose_compare）。
struct PnpBranchState {
  bool initialized = false;
  cv::Matx33d reference[2] = {cv::Matx33d::eye(), cv::Matx33d::eye()};
  double score = 0.0;   // >0 偏向 reference[0]
  double decay = 0.85;  // 每帧衰减
  double limit = 4.0;   // 证据饱和
};

struct PnpPose {
  cv::Matx33d rotation_camera_object = cv::Matx33d::eye();
  cv::Vec3d translation_camera_object_m{};
};

// 返回全部 IPPE 候选及各自的深度、重投影残差。
PnpResult solve_pnp_observation(const PnpInput& input, const CameraCalibration& calibration,
                                const PnpOptions& options = {});

// 独立检查候选和返回数量，便于覆盖负深度等异常情况。
PnpCandidate evaluate_pnp_candidate(const PnpInput& input, const CameraCalibration& calibration,
                                    const cv::Vec3d& rvec, const cv::Vec3d& tvec, int solver_index);
std::string pnp_candidate_count_error(int reported_count, std::size_t rotation_count,
                                      std::size_t translation_count);

// X_center = B * X_marker + c；由 marker 位姿换算 CENTER 位姿。
std::optional<PnpPose> marker_pose_to_center(const PnpPose& camera_from_marker,
                                             const cv::Matx33d& B_center_from_marker,
                                             const cv::Vec3d& c_center_m);

enum class TrackPhase { Lost, Detecting, Tracking, TempLost };
struct LightbarModel {
  PnpInput prototype;
  cv::Matx33d center_from_model_rotation = cv::Matx33d::eye();
  cv::Vec3d center_from_model_translation_m{};
  std::array<std::vector<cv::Point3d>, 2> lamp_meshes;
};
struct TrackingParameters {
  double prediction_horizon_ms = 250;
  double reprojection_limit_px = 3;
  double association_gate_px = 100;
  double max_speed_mps = 8;
  // 目标距离门限（米）。考核三类目标都在 3–6 m，场地灯具/围挡配出的伪装甲 PnP 距离
  // 通常 10–34 m。这类"观测"会把关联锚点（用 3D 位置投影回图像）甩到上百像素外，
  // 造成"每帧关联失败 → 永远 DETECTING"的死锁（实测旋转靶 0 发）。超过门限直接
  // 当作无观测处理，让跟踪器 coast/重捕，而不是拿它去更新状态。
  double max_target_range_m = 8.0;
  double max_gap_s = 0.25;
  double temp_lost_s = 0.20;
  double velocity_window_s = 0.12;
  std::optional<double> expected_model_normal_z;
  double normal_prior_weight_px = 0;
  bool mesh_refinement_enabled = false;
  // mesh 精修失败时的近似位姿回退（默认关）。近距离（约 2 m）上，虚拟灯条端点
  // 平面模型与真实透视的失配会被 3 px 门限拒绝，当前实现直接 miss → 全程 LOST、
  // 0 发射（2026-11-26 验收距离扫描复现）。开启后：若最优 PnP 候选本身满足 caller
  // 重投影门限且距离 <= max_range，则使用该候选的近似位姿继续跟踪。
  // 只允许近距离使用，避免中远距用未精修位姿污染命中率；必须 A/B 验证。
  bool mesh_refine_fallback = false;
  double mesh_refine_fallback_max_range_m = 2.6;
  // W3 网格精修降本旋钮（默认值 = 改动前行为）。YAML 同名键可覆盖，环境变量
  // RM_MESH_REFINE_* 优先级最高，便于现场 A/B 不改配置文件。
  int mesh_refine_max_iterations = 20;
  bool mesh_refine_selected_only = false;
  int mesh_refine_skip_frames = 1;
  double mounting_constraint_weight_px = 20;
  int confirm_frames = 3;
  bool continuous_association = true;
  // 执行链路的额外提前量补偿（秒）；0 表示只补偿图像年龄与弹道飞行时间。
  double aim_lead_s = 0.025;
  // 开火前要求的连续可用观测帧数（相位 TRACKING 且速度有效、无重捕）。
  int fire_stable_frames = 4;
  // 漏检时允许用运动模型外推继续输出的最长时间（秒）；0 = 关闭。
  double coast_s = 0.05;
  // 静止/近静止目标的独立 coast 时长：6 m 静止靶的漏检主要来自远距灯条
  // 闪烁，速度接近 0，外推 100 ms 风险低；运动目标仍用较短的 coast_s，
  // 避免正弦/旋转外推误差。两者分开，便于 A/B 与回退。
  double coast_static_s = 0.10;
  // 整车旋转模型可用时的 coast 时长：相位/半径已知，120 ms 外推误差 ~2 mm，
  // 比低阈值重检可靠。换板瞬间的连续 2–4 帧漏检靠它维持控制与开火。
  double coast_rotation_s = 0.12;
  // 横向正弦预测（旋转/平移靶）：默认关闭，A/B 后决定是否启用。
  bool lateral_model_enabled = false;
  double lateral_window_s = 1.20;
  double lateral_max_residual_m = 0.06;
  // 整车旋转状态估计（转轴/半径/角速度/相位）。
  RotationParameters rotation;
  // 瞄准竖直偏置（米）：单目 PnP 中心与真实板心的系统性高度差。实测静止靶
  // 3 m / 6 m 弹着点都在板心上方 41 mm（两次会话 p10–p90 < 1 mm），把解算目标
  // 下压该值即可把弹着点移回板心，垂直可用余量从 +19 mm/-102 mm 变为 ±62 mm。
  double aim_vertical_bias_m = 0.0;
  // 提前量整体偏置（秒，正=多给）。标定依据见 lessons/lesson05_aiming.cpp 的注释。
  double aim_lead_bias_s = 0.0;
  // 选板迟滞：新板要比当前板"明显更正对"才切换（0.10 = 约 6°）。调大 = 换板更少、
  // 换板瞬间的云台到位损失更少，但有时会打更斜的板。
  double aim_slot_hysteresis = 0.10;
  // 选板提前量（秒）：按"命中时刻 + 提前量"选板，让云台在真正换板前就开始转。
  // 换板瞬间云台要重新到位（4.5 m 上 0.3 m 的跳变 ≈ 26 ms），提前 30 ms 换板可以
  // 让到位在换板时已经完成，把原来丢掉的 1-2 帧开火捡回来。
  double aim_slot_lookahead_s = 0.030;
  // PnP 支解联合选解（IPPE 双解 + 迭代解 + 时序支解证据累积）。默认关。
  bool pnp_joint_selection = false;
  double pnp_branch_margin_px = 2.0;   // 连续支解比最优差多少以内仍然优先
  double pnp_branch_switch_margin = 0.5;
  // 旋转靶开火朝向门控：命中时刻预测朝向 n·(-u) 低于该值不开火（0=不门控）。
  double fire_min_facing = 0.0;
  std::array<std::optional<LightbarModel>, 2> models;
};
struct TrackSample {
  TimePoint time;
  Eigen::Vector3d position;
};
struct TrackingState {
  TrackingParameters parameters;
  std::vector<PnpResult> current_pnp_observations;
  TrackPhase phase = TrackPhase::Lost;
  std::optional<Armor> selected;
  std::optional<PnpPose> center_pose_camera;
  std::optional<PnpPose> model_pose_camera;
  std::optional<Target> target;
  Eigen::Matrix3d reference_from_camera = Eigen::Matrix3d::Identity();
  Eigen::Vector3d camera_origin_reference = Eigen::Vector3d::Zero();
  std::deque<TrackSample> history;
  // 运动模型库：用最近 1.6 s 的板心位置与板法线拟合多种模型，按"匹配提前量
  // 的在线验证误差"选择，供第五讲按命中时刻预测板心位置。
  MotionBank motion_bank;
  // 水平距离的长时平滑（只用于弹道解算的距离项）。放在状态里而不是 Target 里，
  // 这样换板/重捕清空 Target 时不会把平滑值一起丢掉。
  double range_smoothed = 0;
  // 板心高度的 EMA（只用于弹道解算的竖直项），理由同 range_smoothed。
  double height_smoothed = 0;
  TimePoint last_call{}, last_seen{};
  std::size_t generation = 0;
  int confirmations = 0;
  bool observed = false;
  bool velocity_valid = false;
  bool reacquired_this_frame = false;
  // 连续可用观测帧数（换板/重捕/丢失会清零）。用于"预测可信后再开火"的
  // 质量门控：刚重捕时速度只有 2 个样本，预测误差大，此时抢射会显著拉低命中率。
  int stable_frames = 0;
  // 横向正弦拟合历史（1.2 s），与短窗速度 history 分开。
  std::deque<TrackSample> lateral_history;
  // 整车旋转估计器（观测缓冲 + 拟合），每帧喂入板心与朝外法线。
  RotationEstimator rotation_estimator;
  // 最近一次有效的整车旋转估计（带自己的 anchor 时间）。估计器逐帧重建，个别帧
  // 拟合不通过时若立刻退回"位置+速度"链路，俯仰/距离会在 0.35 m 噪声上跳一下，
  // 开火门控随即失败；这里在估计短暂失效时沿用最近一次有效结果（相位按 ω 外推）。
  RotationEstimate last_rotation;
  // 目标位置/速度滤波（各向异性测量噪声的恒速卡尔曼）。旋转靶由整车模型接管，
  // 这里只用于静止/平移；旋转模型匹配到换板槽位时重置滤波器，避免它把换板的
  // 0.2–0.4 m 跳变平滑掉。
  TargetFilter target_filter;
  // 整车旋转估计连续有效的帧数。用于区分"真的在转"（旋转靶：连续几十帧有效）和
  // "单帧误判"（平移/静止靶：偶发 1-3 帧有效），据此决定目标滤波器是否旁路。
  int rotation_streak = 0;
  // 最近一次"运动模型判定目标在平移"（正弦/二次模型有效）的单调时钟秒数。
  // 旋转模型的瞄准/锁存路径用它做旁路保护：平移靶上的伪旋转会让瞄点偏 0.3–0.8 m。
  double last_translation_motion_t = -1e9;
  // PnP 镜像支解的时序状态（见 PnpBranchState）。
  PnpBranchState pnp_branch;
  // 上一帧选中的槽位（选板迟滞用）：两块板交替"最正对"时不让瞄点每帧跳 0.3 m。
  int aim_slot = -1;
  // W3：mesh 精修降频用的帧计数（仅 mesh_refine_skip_frames>1 时递增，默认不改变行为）。
  std::uint64_t mesh_refine_tick = 0;
  bool mesh_refinement_used = false;
  double mesh_reprojection_rmse_px = std::numeric_limits<double>::quiet_NaN();
  std::string diagnostic;
};
TrackingState load_tracking_state(const std::string& path);
const char* track_phase_name(TrackPhase phase);
std::optional<Target> update_lightbar_track(const std::vector<Armor>& armors, TimePoint timestamp,
                                            const Eigen::Quaterniond& imu_q,
                                            const CameraCalibration& calibration,
                                            TrackingState& state);
std::optional<Eigen::Vector3d> predict_target(const TrackingState& state, double horizon_ms);
std::vector<cv::Point2d> project_prediction(const TrackingState& state,
                                            const CameraCalibration& calibration,
                                            double horizon_ms);
}  // namespace training
