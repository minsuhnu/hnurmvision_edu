#pragma once

#include <array>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace training {

// 目标运动模型族。原始实现只有匀速（Linear）一种，在正弦往复平移靶和 2 rad/s
// 旋转靶上都有系统性提前量误差：
//   * 平移靶（4.5 m，峰值 1.0 m/s）真实轨迹是 x = A sin(w t)，0.21 s 提前量下
//     匀速模型横向误差 p50 4.2 cm / p90 6.6 cm；正弦模型可降到 0.6 cm。
//   * 旋转靶（2 rad/s）四块板绕车体轴转动，半径约 0.21 m。板面观测的"中心"
//     沿光轴方向存在正面平行假设的深度偏差（视板越斜距离越远），用 80 ms 窗差分
//     估速会得到 ±2.5 m/s 的伪径向速度；一旦换板还得重新收敛速度。用板法线
//     （方向量，深度偏差不影响）估计整车角速度，并按命中时刻选最正对的板，
//     可以跨换板连续预测。
// 选择方式不是固定规则，而是"匹配提前量的在线验证"：用 h 秒前的数据拟合模型、
// 预测当前观测，比较横向/垂直误差，取误差最小者（带滞回，偏向简单模型）。
enum class MotionKind : int { Linear = 0, Quadratic = 1, Sinusoid = 2, Turret = 3 };

const char* motion_kind_name(MotionKind kind);

// 参考时刻（anchor）建立正交基：
//   los     —— 云台原点指向目标的单位向量（沿视线）
//   up      —— 与 los 垂直、尽量接近世界 +z 的单位向量
//   lateral —— up × los，水平方向的横向轴
// 三者正交归一，因此 position = los*range + lateral*lat + up*ver 对 anchor 观测精确成立。
// 视线方向、横向、竖直三个分量都参与建模：目标沿视线运动时（例如近距离俯仰
// 变化剧烈或目标朝自己移动）不会被丢掉。
struct TargetMotion {
  MotionKind kind = MotionKind::Linear;
  Eigen::Vector3d los = Eigen::Vector3d(1, 0, 0);
  Eigen::Vector3d lateral = Eigen::Vector3d(0, 1, 0);
  Eigen::Vector3d up = Eigen::Vector3d(0, 0, 1);
  double range = 0;   // 参考时刻沿 los 的距离
  double lat = 0;     // 参考时刻沿 lateral 的偏移
  double ver = 0;     // 参考时刻沿 up 的偏移
  // Linear / Quadratic
  double range_v = 0, range_a = 0;
  double lat_v = 0, lat_a = 0;
  double ver_v = 0, ver_a = 0;
  // Sinusoid：三个分量共用同一角频率
  double omega = 0;
  double range_mean = 0, range_amp = 0, range_phase = 0;
  double lat_mean = 0, lat_amp = 0, lat_phase = 0;
  double ver_mean = 0, ver_amp = 0, ver_phase = 0;
  // Turret：整车绕竖直轴旋转，板心 = 转轴 + radius*(朝外法线)
  Eigen::Vector3d normal = Eigen::Vector3d(0, 0, -1);  // 参考时刻朝外法线（指向云台一侧）
  double center_lat = 0;  // 转轴在横向上的偏移
  double radius = 0.21;   // 板心到转轴的距离
  double turn_rate = 0;   // rad/s，绕世界 +z
  int slot = 0;           // 当前选中的板槽位（0..3），便于日志
  double confidence = 0;  // 0..1，来自在线验证误差
  bool valid = false;     // 是否由模型库产出（否则调用方回退匀速外推）

  // 预测 dt 秒后的板心位置（dt 可正可负，单位秒）。
  // forced_slot>=0 时强制使用该槽位（用于换板一致性检验），否则自动选最正对的板。
  Eigen::Vector3d position_at(double dt, int forced_slot = -1) const;
  // 预测 dt 秒后所选板槽位的槽位号（仅供日志）。
  int slot_at(double dt) const;
};

struct MotionObservation {
  double t = 0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();  // 未归一化；has_normal=false 时忽略
  bool has_normal = false;
};

// 运动模型库：保存最近一段观测，按"匹配提前量验证误差"选择模型。
class MotionBank {
 public:
  struct Configuration {
    bool enabled = true;
    double validation_horizon_s = 0.20;  // 用多久以前的数据预测当前
    double history_s = 1.6;              // 最长历史
    // 平移靶（3.14 s 周期的正弦）上 1.1 s 窗只覆盖 1/3 周期，正弦拟合的相位/幅值
    // 约束太弱，模型库里 73% 的帧都退化成匀速外推，0.24 s 提前量因此留下 6–15 cm
    // 的横向误差。加长到 2.0 s（覆盖 2/3 周期）并把二次模型窗从 0.20 s 放到 0.35 s
    // （对 1 m/s 峰值、2 m/s² 加速度的往复运动，二次外推的截断误差 < 1 cm）。
    double sinusoid_window_s = 2.0;      // 正弦拟合窗
    double quadratic_window_s = 0.35;
    double linear_window_s = 0.10;
    double turret_window_s = 0.65;
    bool turret_enabled = false;         // 整车旋转模型（当前仿真上不优于局部分段预测，默认关闭）
    double turret_min_rate = 0.6;        // rad/s，低于此值不认为整车在转
    double turret_min_radius = 0.05;
    double turret_max_radius = 0.45;
    double switch_gate_m = 0.12;         // 板间跳变阈值（与跟踪层一致）
    // 只有"匹配提前量验证误差"低于该值、且明显优于匀速外推的高阶模型才会被采用；
    // 否则一律回退匀速外推（等价旧实现）。这是把"模型可能变差"的风险关掉的关键闸门。
    double max_error_m = 0.08;
    double linear_improvement = 0.80;    // 高阶模型误差需低于匀速的该比例
    // 弹道距离平滑：实测对旋转靶是负向（引入 ~0.2° 俯仰系统偏移，吃掉 0.4° 的
    // 到位容差），因此默认关闭；保留开关供 A/B。
    bool smooth_range = false;
  };

  void configure(const Configuration& config) { config_ = config; }
  const Configuration& configuration() const { return config_; }

  void reset();
  // 每帧调用一次：追加观测、做匹配提前量的在线验证、更新缓存模型。
  void observe(const MotionObservation& observation);
  // 本帧（含本次观测）选中的模型，以及上一帧的模型（用于换板一致性检验）。
  const std::optional<TargetMotion>& current() const { return current_; }
  const std::optional<TargetMotion>& previous() const { return previous_; }
  // 内部使用：按当前验证误差重新拟合并选出模型。
  std::optional<TargetMotion> estimate();
  // 各模型最近一次匹配提前量的验证误差（米），用于日志与调试；不可用为负数。
  std::string debug_string() const;

  MotionKind selected_kind() const { return selected_; }
  double validation_error(MotionKind kind) const;
  bool empty() const { return samples_.empty(); }
  std::size_t size() const { return samples_.size(); }

 private:
  struct Frame {
    Eigen::Vector3d los{1, 0, 0};
    Eigen::Vector3d lateral{0, 1, 0};
    Eigen::Vector3d up{0, 0, 1};
  };
  struct Point {
    double t;    // 相对 anchor 的秒（<=0）
    double range;
    double lat;
    double ver;
    Eigen::Vector3d normal;
    bool has_normal;
    bool discontinuity = false;  // 与上一条样本之间发生了换板/跳变
    bool big_jump = false;       // 与上一条样本之间跳变 >0.6 m（重捕鬼影/坏关联）
  };
  std::optional<TargetMotion> fit(MotionKind kind, double cutoff) const;
  std::vector<Point> points(double cutoff, const Frame& frame, Eigen::Vector3d* anchor_position,
                            double* anchor_time) const;
  void validate();

  Configuration config_{};
  std::deque<MotionObservation> samples_;
  std::array<double, 4> error_{{0.0, 0.0, 0.0, 0.0}};
  std::array<bool, 4> available_{{false, false, false, false}};
  MotionKind selected_ = MotionKind::Linear;
  MotionKind previous_kind_ = MotionKind::Linear;
  std::optional<TargetMotion> current_{};
  std::optional<TargetMotion> previous_{};
  std::size_t frames_ = 0;
};

}  // namespace training
