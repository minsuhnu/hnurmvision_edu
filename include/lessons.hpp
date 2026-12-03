#pragma once
#include "types.hpp"
#include "tracking_state.hpp"
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

namespace training {
// 设置检测层配对策略（启动时调用一次；未调用时使用默认的"小板优先"策略）。
void configure_detection(const DetectionOptions& options);
std::vector<Armor> lesson03_detection(const cv::Mat& image);
// 运行时提示：只在对"整车旋转模型有效"的目标（旋转靶）时开启粘连灯条再分割。
void set_rotation_split_hint(bool enabled);
// 运行时提示：只在目标处于整车旋转模型有效状态（旋转靶）时才启用全局最优配对。
// 开关总闸仍是 RM_PAIR_GLOBAL（默认关）；hint 默认 true，因此离线回放/未接 hint 的
// 调用方行为与"只按 env 开关"一致；生产链路每帧按跟踪状态设置，静止/平移靶保持旧贪心。
void set_global_pairing_hint(bool enabled);
// ROI 内的低阈值灯条检测（旋转靶 ~45° 相位时外圈灯条过不了严格阈值，整帧丢检；
// 用跟踪器给出的预测 ROI 做局部低阈值兜底，避免把场地灯带/虚线配成伪装甲）。
// roi 使用原图坐标；返回的角点已换算回原图坐标。
std::vector<Armor> lesson03_detection_roi(const cv::Mat& image, const cv::Rect& roi,
                                          double threshold);
std::optional<Target> lesson04_tracking(const std::vector<Armor>& armors,
    TimePoint timestamp, const Eigen::Quaterniond& imu_q, const CameraCalibration& calibration, TrackingState& state);
// extra_lead_s: 在"图像时间→解算时间"之外再补偿的执行链路时延（发布、仿真收帧、
// 云台到位、击发），用于运动目标的提前量；静止目标不受影响。
// vertical_bias_m: 解算目标高度的系统偏置（米，正=目标被观测得偏高）。静态靶实测
// 弹着点在板心上方 41 mm，把它下压即可回到板心（详见 configs/lesson05_tracking.yaml）。
// lead_bias_s: 提前量偏置（秒）。实测平移靶弹着点相对板心系统性地偏移
// 0.047 m / (1 m/s)，等价于提前量多给了约 47 ms（图像时间戳早于真实渲染时刻，
// image_age 被高估）。这里允许把提前量整体修正一个固定值，正=多给。
Command lesson05_aiming(const Target& target, TimePoint timestamp, double bullet_speed,
                        double extra_lead_s = 0.0, double vertical_bias_m = 0.0,
                        double lead_bias_s = 0.0);
}  // namespace training
