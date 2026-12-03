#pragma once
#include "types.hpp"
#include <algorithm>
#include <cmath>

namespace training {
// 角度等价比较（rad），结果与是否跨 ±pi 无关。
inline bool angle_near(double a, double b, double tolerance) {
  return std::isfinite(a) && std::isfinite(b) &&
         std::abs(std::remainder(a - b, 2 * kPi)) < tolerance;
}

// 开火稳定判据。原实现比较"当前指令 vs 上一条指令"，对持续跟踪的运动目标
// 会系统性误杀：旋转靶的指令 yaw 每帧变化 0.005–0.035 rad，远大于 0.01 rad
// 容差，导致有控制但只有少数帧允许开火。物理上有意义的是：
//   1) 云台实测姿态已收敛到本帧解算指令附近（否则子弹方向不是预期方向）；
//   2) 本帧指令相对上一条指令没有跳变（目标跳变/换板/重捕获瞬间不抢射）。
// yaw 与 pitch 分开给容差：靶板水平半宽远大于垂直半高，垂直误差更致命。
inline bool gimbal_settled(const Command& current, const Command& previous,
                           double measured_yaw, double measured_pitch,
                           double yaw_tolerance, double pitch_tolerance = 0.0,
                           double command_jump_tolerance = 0.08) {
  if (!std::isfinite(yaw_tolerance) || yaw_tolerance <= 0) return false;
  if (!(pitch_tolerance > 0)) pitch_tolerance = yaw_tolerance;
  if (!std::isfinite(pitch_tolerance) || !std::isfinite(command_jump_tolerance) ||
      command_jump_tolerance < std::max(yaw_tolerance, pitch_tolerance))
    return false;
  return angle_near(measured_yaw, current.yaw, yaw_tolerance) &&
         angle_near(measured_pitch, current.pitch, pitch_tolerance) &&
         angle_near(current.yaw, previous.yaw, command_jump_tolerance) &&
         angle_near(current.pitch, previous.pitch, command_jump_tolerance);
}
}  // namespace training
