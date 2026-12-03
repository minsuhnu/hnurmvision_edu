#pragma once
#include "types.hpp"
#include <array>
#include <string>
namespace training {
struct Config {
  bool display = true;
  bool allow_fire = false;
  // yaw 容差；pitch 容差默认与 yaw 相同（可单独配置，垂直方向更敏感）。
  double fire_tolerance_rad = 0.01;
  double fire_pitch_tolerance_rad = 0.0;
  // 相邻两条已接受指令的最大跳变；超过说明目标跳变/重捕获，不抢射。
  double fire_command_jump_rad = 0.08;
  // 俯仰机械限位（第二讲 §3.4 的安全要求）：|pitch| 超过该值直接判为无效指令。
  // 默认与仿真器云台限位一致（0.785 rad = 45°）。
  double pitch_limit_rad = 0.785;
  // 指令短间隙容忍：控制中断不超过该时长时，上一帧指令仍用于跳变判据，
  // 避免每次短暂丢检后白白损失 1–2 帧开火机会。
  double control_gap_hold_ms = 100.0;
  std::array<double, 9> camera_matrix{
      1303.6753236814714, 0, 720, 0, 1303.6753236814714, 540, 0, 0, 1};
  std::array<double, 5> distort_coeffs{0, 0, 0, 0, 0};
  std::array<double, 9> camera_to_gimbal{
      0, 0.4226182617, 0.9063077870, -1, 0, 0,
      0, -0.9063077870, 0.4226182617};
  std::array<double, 3> camera_to_gimbal_translation{0, 0, 0};
  // 检测层配对策略（simulation.yaml 的 detection: 段，可选）。
  double detection_max_bar_ratio = 3.0;
  bool detection_prefer_adjacent = true;
  // 图像分辨率（像素）。仅用于选板中心锚点/角点边界；运行时若实际图像尺寸不同，
  // RealtimeProcessor 会按真实尺寸更新，避免现场换分辨率后整条链路口径错误。
  unsigned image_width = 1440;
  unsigned image_height = 1080;
};
Config load_config(const std::string& path);
CameraCalibration load_calibration(const Config& config);
}
