#pragma once

// 整车旋转状态估计（针对小陀螺/旋转靶）。
//
// 现有跟踪器只为"被观测到的那块装甲板"维护 position/velocity：四块板每隔
// (pi/2)/omega 秒换一次，每次换板都要重新收敛速度，而命中提前量（图像年龄 +
// 弹道飞行 ≈ 0.2 s）远大于换板间隔，于是旋转靶的提前量长期处在"刚重新学习"的
// 暂态里。本模块不再单独预测一块板，而是估计整车状态：
//
//   转轴位置 C、板心半径 R、角速度 omega、相位 phi（板心相对"正对方向"的转角）
//
// 关键设计：**用方位角（方向）而不是三维位置做拟合**。单目 PnP 的距离噪声在
// 旋转靶上实测 ±0.35 m（相邻板半径只有 0.21 m），三维位置拟圆必然失败；而横向
// 方位角由像素位置决定，误差 ~0.2°，板心横向偏移 R*sin(phi) 在 4.5 m 处对应
// ±2.7°，信噪比足够。于是：
//
//   delta_i = 板心相对"枪口→转轴"方向的横向夹角
//   sin(phi_i) = delta_i * d0 / R          （d0 = 转轴距离）
//
// 相邻槽位相差 pi/2，换板只是相位跨分支，不再中断跟踪；命中时刻可预测四块板的
// 位置与朝向，按届时最正对己方的一块选板。所有输入用观测时间（秒，单调时钟）。

#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <optional>
#include <string>

#include <Eigen/Geometry>

namespace training {

// 装甲板安装倾角：小板 125 mm 高、外法线向上倾斜约 15°。只用水平法线做朝向
// 评分（倾角对 n·(-u) 的影响 < 4%），避免 IPPE 二义性带来的符号噪声。
constexpr double kArmorNormalTilt = 0.2588190451;  // sin(15 deg)

struct RotationParameters {
  bool enabled = true;
  double window_s = 1.20;      // 参与拟合的历史长度
  double min_window_s = 0.35;  // 至少覆盖的时间
  int min_samples = 8;
  double max_gap_s = 0.25;     // 与上一帧间隔超过此值则丢弃更早的历史
  double nominal_radius = 0.210;  // 小板板心到转轴距离（仿真/实车量级）
  double radius_min = 0.14;
  double radius_max = 0.32;
  double min_rate = 0.8;   // rad/s；低于此不认为整车在转
  double max_rate = 9.0;
  double max_phase_residual_rad = 0.20;  // 相位直线拟合 RMS 上限（含 PnP 横向噪声）
  double min_lateral_span_m = 0.06;      // 窗口内横向偏移范围下限（静止靶不会通过）
  double max_normal_radial_angle_rad = 1.2;  // 法线与径向方向一致性（宽松）
  // 法线水平方位角跨度下限（度）。整车在转时板法线会扫过几十度（实测旋转靶
  // p10/p50/p90 = 23/39/68°），平移/静止靶的"法线"几乎不变（p50/p90 = 8.8/12°、静止 0°）。
  // 用它把"目标其实没在转"的窗口拒掉——实测平移靶上误用整车模型的射击命中率 0–6%
  // （GT 弹着横向偏 0.56–0.71 m），这是修复该错误的关键判据。0 = 关闭（旧行为）。
  double min_normal_azimuth_span_deg = 18.0;

  // ---- W5（2026-11-27）观测一致性预筛：默认全部关闭（=旧行为），供 A/B 打开 ----
  // 背景：4.5 m 旋转靶的 aim.jsonl 里混有 8–15 m 远物被配成"装甲板"的错误关联
  //（角点只有 ~9 px，PnP 伪板心 8–15 m）与跨板伪配对，横向偏移可达 2–17R。相位
  // 拟合的 asin 截断会把它们映射成 ±90° 的"合法"相位分支，trim 洗不掉，整窗
  // phase_residual 冲到 0.17–0.21 rad 被 8° 门限拒绝 —— 这是 rotation_used 只有
  // 43–50% 的主因（离线复算：phase_residual 占无效原因 50–55%）。这里只按物理
  // 约束剔除坏观测，随后的相位拟合、角速度搜索与所有门限与旧实现完全一致。
  //
  // 距离一致性：旋转靶板心的水平距离在一个窗口里几乎不变（板心横向 ±0.15 m
  // 只贡献 ≤2 cm 径向变化），|p_xy| 偏离窗口中位值超过该值的观测必为错误关联/
  // 坏 PnP。用水平距离而不是"沿视线深度"：后者依赖尚未估计的 los，坏观测会把
  // 圆周均值的 los 拉偏 ~1.8°（4.5 m 上 14 cm 横向偏置），反而让整窗拟合崩掉。
  // 平移/静止靶的距离同样稳定，因此该门控对它们的负样本拒绝没有影响（离线复算
  // 5 个平移会话 + 2 个静止会话：rotation_used 仍为 0–0.4%，与基线一致）。
  // 0 = 关闭（旧行为）；A/B stage-1 建议 1.0 m。
  double max_depth_deviation_m = 0.0;
  // 圆内一致性：刚性旋转靶的板心必然在半径 R 的圆上，|横向偏移| > ratio*R 的
  // 观测只能是坏 PnP 支解/伪配对。只把圆内样本送进相位拟合（0 = 关闭）。
  // 注意：单独用它会把平移靶的"小圆弧段"也拟合通过（离线复算平移靶冒 6–16%
  // 伪 valid），必须配合下面的越界连续性判据一起用。
  double phase_max_lateral_ratio = 0.0;
  // 连续越界样本的最大允许帧数（0 = 关闭）：旋转靶的越界是孤立坏帧，平移靶的
  // 越界是连续几十帧（0.5 m 横移 = 2.4R）。超过该长度判定窗口为"平移不是旋转"。
  // 与 phase_max_lateral_ratio 配套使用；A/B stage-2 建议 10。
  int max_lateral_outlier_run = 0;
  // 估计短暂无效时沿用最近一次有效估计（相位按 ω 外推）的最长时间（秒）。
  // 旧实现硬编码 250 ms。旋转靶换板/坏观测间隙 0.2–0.4 s，450 ms 可把控制断点
  // 补上；ω 误差 <0.06 rad/s 时 450 ms 相位外推误差 <0.03 rad（板心横向 <1 cm）。
  // 默认 0.25 = 旧行为，YAML latch_ms / env RM_ROTATION_LATCH_MS 可回退。
  double latch_s = 0.25;

  // ---------------------------------------------------------------------------
  // W7（2026-11-30）离线 A/B 改进项。全部默认 = 关闭（旧行为），env 可覆盖：
  //   RM_ROTATION_ROBUST_OUTLIER=1  越界样本按"坏关联"剔除而不是整窗拒绝
  //   RM_ROTATION_MAD_REFIT=1       收敛后按残差中位数/MAD 再剔 1–3 个坏样本重拟合一次
  //   RM_ROTATION_OMEGA_STEP=0.1    角速度候选网格步长（旧 0.5 rad/s）
  //   RM_ROTATION_WEIGHTED=1        相位 LS 按 recency 加权（锚点时刻权重最高）
  //   RM_ROTATION_PER_SLOT=1        估计 4 个槽位的相位偏移（和=0）与半径差并在
  //                                 slot_center/slot_normal 中使用
  //   RM_ROTATION_UNSEEN_HEIGHT=1   窗口内没见到的槽位高度用已见槽位均值填充（旧=0）
  //   RM_ROTATION_NORMAL_TILT=1     slot_normal 叠加 15° 安装倾角（旧=纯水平）
  // 默认值保持与 d70b2bc5 完全一致。
  // 闭环 A/B（2026-11-30，opencv 旋转 2×2 attempts）：base best/mean 66.06/65.08
  // （3/4 attempt 有效）→ robust best/mean 70.09/67.70（4/4 有效），Δbest +4.03、
  // Δmean +2.62；离线 rotation_used 覆盖 88.4%→94.0%、平移负向保护不变差。
  // 因此默认开启；RM_ROTATION_ROBUST_OUTLIER=0 可回退。
  bool robust_outlier_trim = true;
  bool mad_refit = false;
  double omega_grid_step = 0.5;
  bool weighted_phase_ls = false;
  bool per_slot_correction = false;
  bool unseen_slot_height_mean = false;
  bool normal_tilt_correction = false;
};

// 一次拟合得到的整车状态。anchor 是拟合窗口最后一帧的观测时间（秒，单调时钟）。
struct RotationEstimate {
  bool valid = false;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();  // 转轴参考点（水平位置 + 平均板心高度）
  Eigen::Vector3d los = Eigen::Vector3d(0, -1, 0);   // 单位向量：枪口→转轴（水平）
  Eigen::Vector3d lateral = Eigen::Vector3d(1, 0, 0);  // 垂直于 los 的水平单位向量
  double radius = 0.21;
  double omega = 0.0;   // rad/s，d(phi)/dt
  double phase = 0.0;   // anchor 时刻 0 号槽位的 phi（0 = 正对枪口）
  double anchor_t = 0.0;
  std::array<double, 4> height{{0, 0, 0, 0}};  // 各槽位板心相对 center.z 的高度
  double phase_residual = 0.0;
  double lateral_residual = 0.0;
  int samples = 0;
  int slots_seen = 0;
  // W7 per-slot correction (default 0 = old behaviour). Phase offsets are in radians,
  // mean-removed (sum == 0); radius deltas are metres relative to `radius`; heights
  // share the same slot numbering as `phase` (branch-aligned to the previous estimate).
  std::array<double, 4> slot_phase_offset{{0, 0, 0, 0}};
  std::array<double, 4> slot_radius_delta{{0, 0, 0, 0}};
  bool per_slot_valid = false;
  bool normal_tilt = false;

  static double slot_phase(double phase_at_anchor, double omega, double dt, int slot) {
    return phase_at_anchor + omega * dt + slot * (3.14159265358979323846 / 2.0);
  }
  // W7: per-slot phase/radius correction (slot in [0,4), wraps); 0/0 = old behaviour.
  double slot_phase_corrected(double phase_at_anchor, double omega, double dt, int slot) const {
    const double base = slot_phase(phase_at_anchor, omega, dt, slot);
    if (!per_slot_valid) return base;
    const int index = ((slot % 4) + 4) % 4;
    return base + slot_phase_offset[static_cast<std::size_t>(index)];
  }
  double slot_radius(int slot) const {
    if (!per_slot_valid) return radius;
    const int index = ((slot % 4) + 4) % 4;
    return std::max(0.05, radius + slot_radius_delta[static_cast<std::size_t>(index)]);
  }
  // anchor 之后 dt 秒、槽位 slot 的板心位置与水平朝外法线。
  Eigen::Vector3d slot_center(double dt, int slot) const;
  Eigen::Vector3d slot_normal(double dt, int slot) const;
  // 从 origin（枪口）看向 dt 秒后的 slot 板：n·(-u)。+1 正对，0 侧向，<0 背向。
  double facing(double dt, int slot, const Eigen::Vector3d& origin) const;
  int best_slot(double dt, const Eigen::Vector3d& origin, double* facing_out = nullptr) const;
  // 槽位板心的瞬时速度（圆周运动切向速度）。
  Eigen::Vector3d slot_velocity(double dt, int slot) const;
};

// 观测缓冲 + 拟合。每次跟踪到一块板就 observe 一次；estimate() 返回当前窗口的
// 整车状态（不可靠时 valid=false）。
class RotationEstimator {
 public:
  void configure(const RotationParameters& parameters);
  const RotationParameters& parameters() const { return parameters_; }
  void reset();
  void observe(double t, const Eigen::Vector3d& position, const Eigen::Vector3d& normal);
  std::optional<RotationEstimate> estimate() const { return current_; }
  bool empty() const { return samples_.empty(); }
  std::size_t size() const { return samples_.size(); }
  int last_slot() const { return last_slot_; }
  std::string debug_string() const;
  // 最近一次 recompute 的失败原因（诊断用，成功时清空）。
  const std::string& last_reason() const { return last_reason_; }

 private:
  struct Sample {
    double t = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
  };
  void trim(double newest);
  void recompute();
  RotationParameters parameters_{};
  std::deque<Sample> samples_;
  std::optional<RotationEstimate> current_{};
  int last_slot_ = 0;
  std::string last_reason_;
};

}  // namespace training
