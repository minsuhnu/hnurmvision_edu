#pragma once
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <array>
#include <chrono>
#include <cstdint>

#include "motion_predictor.hpp"
#include "rotation_model.hpp"

namespace training {
using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;
constexpr double kPi = 3.14159265358979323846;

// IO 提供的算法输入；错误、连接状态和设备模式留在 IO 层。
struct CameraCalibration {
  cv::Mat matrix; // 3x3 CV_64F，相机光学坐标系
  cv::Mat distortion;
  Eigen::Matrix3d camera_to_gimbal = Eigen::Matrix3d::Identity();
  Eigen::Vector3d camera_to_gimbal_translation = Eigen::Vector3d::Zero();
  unsigned width=0, height=0;
  bool valid() const { return !matrix.empty(); }
};

struct SensorData {
  cv::Mat image;  // CV_8UC3，BGR，独立拥有像素内存
  TimePoint timestamp{};
  Eigen::Quaterniond imu_q = Eigen::Quaterniond::Identity();
  double bullet_speed = 0;  // m/s
  std::int64_t ros_stamp_ns = 0;  // 图像 header 时间戳（ROS 系统时钟），仅用于离线对时/诊断日志
};

// 检测层配对策略。训练/考核场景的三台靶车（STATIC_3 / TRANSLATING_4 / ROTATING_2）
// 全部为小板装甲；旋转时两块相邻板的两条内侧灯条会被配成"跨板伪装甲"
// （bar_horizontal≈3.4–3.8，小板≈2.55），交给 PnP 会解出错误位姿并把跟踪锁死在
// 伪板心上。默认只接受小板候选（bar_horizontal ≤ max_bar_ratio），并优先配对
// 间距最小的灯条（真实同板灯条总是最近的）。
struct DetectionOptions {
  double max_bar_ratio = 3.0;   // 灯条中心间距/灯条长度 的上限；≤0 表示不限制
  // 贪心配对顺序：true = 先配横向比例更小的候选。实测 3 m 静止靶上相邻两块板的
  // 内侧灯条间距 0.075 m（bar_h≈1.4）比真实同板灯条（≈2.4）还小，先配"最近"会
  // 把两块板的各一条灯条抢先配成伪装甲，正面板反而配不出来（瞄点 ±0.21 m 跳变）。
  // 因此默认关闭，回到按几何置信度排序（对称、等长、共面的两条灯条优先）。
  bool prefer_adjacent = false;
};

// 第三讲输出：一块装甲板的图像观测。
struct Armor {
  std::array<cv::Point2f, 4> corners{};  // 左上、右上、右下、左下
  bool large_armor = false;
  int class_id = -1;
  double confidence = 0;
  // 灯条配对几何（仅用于离线诊断跨板伪配对；控制路径不读取）：
  //   bar_horizontal = 两灯条中心水平间距 / 平均灯条长度
  //   bar_vertical   = 两灯条中心竖向错位 / 平均灯条长度
  //   bar_alignment  = 两灯条方向单位向量点积
  float bar_horizontal = 0;
  float bar_vertical = 0;
  float bar_alignment = 0;
};

// 第四讲输出：当前观测时刻的单目标状态。无目标用 std::nullopt 表示。
struct Target {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  // m，IMU稳定系中相对云台原点的目标向量
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // m/s，同一坐标系
  // 更高阶的运动模型（匀速/二次/正弦/整车旋转）。valid=false 时调用方回退
  // position + velocity*dt 的匀速外推，行为与旧实现一致。
  TargetMotion motion{};
  // 平滑后的水平距离（EMA）。单目 PnP 的距离噪声远大于角度噪声，旋转靶实测
  // 3.6–5.4 m 抖动；弹道解算用平滑距离，角度仍用模型的预测方向，可以避免
  // 俯仰指令抖动把大半帧送进"云台未到位"的门控拒绝。
  double range_smoothed = 0;
  // 横向正弦预测（旋转靶）：在参考系 x 上拟合
  // x(dt)=a*sin(omega*dt)+b*cos(omega*dt)+c。只用于命中时刻的 yaw 提前量，
  // y/z 仍走原有运动模型；拟合残差/振幅不达标时 valid=false。
  bool lateral_valid = false;
  double lateral_omega = 0;
  double lateral_a = 0;
  double lateral_b = 0;
  double lateral_c = 0;
  // 整车旋转状态（转轴/半径/角速度/相位 + 四槽位高度）。valid 时第五讲直接按
  // "命中时刻最正对板"预测板心，不再用单板 position/velocity 外推；旋转靶换板
  // 不再触发速度重收敛，静止/平移靶上该字段保持 invalid。
  RotationEstimate rotation;
  // 板心高度的 EMA（alpha=0.25，τ≈45 ms）。单目 PnP 的竖直分量在 6 m 小板上逐帧
  // 抖 ±5 cm，直接进弹道会让俯仰指令抖 ±0.02 rad（远超 0.007 rad 到位容差，
  // 实测 can_fire 从 98.5% 掉到 43.8%）。板心高度在真实运动里基本不变，低通是
  // 纯收益；旋转靶由整车模型直接给四槽位高度，不走这个字段。
  double height_smoothed = 0;
  // 带迟滞的选板结果（0..3，-1 表示未使用）。避免两块板交替"最正对"时瞄点
  // 每帧来回跳 0.3 m，云台永远不满足到位判据。
  int preferred_slot = -1;
};

// 第五讲输出：绝对角使用 rad，IO 边界统一转换单位和方向。
struct Command {
  bool control = false;
  bool shoot = false;
  double yaw = 0;
  double pitch = 0;
  double target_distance = 0;  // m，预测命中位置相对云台原点的距离
  // 命中时刻所选装甲板的朝向评分 n·(-u)：+1 正对、0 侧向、<0 背向。旋转靶上
  // 用于"只对将要在命中时正对的板开火"，其余场景保持 1（不参与门控）。
  double impact_facing = 1.0;
  // 命中时刻是否由整车旋转模型给出（诊断/日志用）。
  bool rotation_model_used = false;
};
}  // namespace training
