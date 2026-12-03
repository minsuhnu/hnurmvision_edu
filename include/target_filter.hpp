#pragma once

// 目标状态滤波：恒速模型卡尔曼滤波 + **各向异性测量噪声**。
//
// 单目 PnP 的误差在两个方向上量级完全不同：横向（垂直视线）由像素决定，误差
// ~1–2 cm；沿视线方向的深度由目标尺寸（4.5 m 处 40 px）决定，误差 ~35 cm。
// 直接用"位置差分"估速时，深度噪声会被 80 ms 窗放大成 1–3 m/s 的伪速度，命中
// 提前量（~0.24 s）因此出现 0.2–0.5 m 的横向/距离误差——这正是平移靶两次尝试
// 相差 30 个百分点的直接原因。
//
// 这里把测量噪声建成以视线为轴的椭球：R = σ_depth² u uᵀ + σ_lat² (I − u uᵀ)，
// 滤波器因此"只信横向、不信深度"，输出平滑的位置与速度。旋转靶由整车旋转模型
// 接管，本滤波器在其换板时重置，不参与换板预测。

#include <Eigen/Dense>

namespace training {

struct TargetFilterParameters {
  double lateral_sigma_m = 0.020;   // 横向测量噪声（1σ）
  double depth_sigma_m = 0.350;     // 沿视线测量噪声（1σ，单目深度）
  double accel_psd = 3.0;           // 过程噪声谱密度（m²/s³），覆盖 1–2 m/s² 机动
  double max_gap_s = 0.30;          // 超过该间隔视为重新捕获，重置滤波器
  // 鲁棒门限：横向新息超过该值视为坏观测（单帧 PnP 角点跳变），只做预测不更新。
  // 不设门限时一次 10 cm 的横向野值就能把速度推到 2–6 m/s，0.24 s 提前量直接
  // 甩出 0.5 m（平移靶偶发的"打飞"就是它）。
  double lateral_outlier_m = 0.08;
};

class TargetFilter {
 public:
  void configure(const TargetFilterParameters& parameters) { parameters_ = parameters; }
  const TargetFilterParameters& parameters() const { return parameters_; }
  void reset();
  // 用一次观测（参考系位置，米）更新；时间单调递增。
  void update(const Eigen::Vector3d& measurement, double t);
  // 在观测时刻 t 之后 dt 秒的预测位置/速度。
  Eigen::Vector3d position_at(double dt) const;
  Eigen::Vector3d velocity() const { return velocity_; }
  Eigen::Vector3d position() const { return position_; }
  bool valid() const { return valid_; }
  double last_time() const { return t_; }

 private:
  void predict_to(double t);
  TargetFilterParameters parameters_{};
  double t_ = 0;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_ = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 6, 6> covariance_ = Eigen::Matrix<double, 6, 6>::Identity();
  bool valid_ = false;
};

}  // namespace training
