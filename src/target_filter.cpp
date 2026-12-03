#include "target_filter.hpp"

#include <cmath>

namespace training {
namespace {
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;
}  // namespace

void TargetFilter::reset() {
  valid_ = false;
  t_ = 0;
  position_.setZero();
  velocity_.setZero();
  covariance_.setIdentity();
}

void TargetFilter::predict_to(double t) {
  const double dt = t - t_;
  if (!(dt > 0.0) || !std::isfinite(dt)) {
    t_ = t;
    return;
  }
  // 状态 [p, v]，恒速模型。
  Matrix6 F = Matrix6::Identity();
  F.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
  Vector6 x;
  x.head<3>() = position_;
  x.tail<3>() = velocity_;
  x = F * x;
  position_ = x.head<3>();
  velocity_ = x.tail<3>();
  // 白噪声加速度过程噪声。
  const double q = parameters_.accel_psd;
  Matrix6 Q = Matrix6::Zero();
  Q.block<3, 3>(0, 0) = (q * dt * dt * dt / 3.0) * Eigen::Matrix3d::Identity();
  Q.block<3, 3>(0, 3) = (q * dt * dt / 2.0) * Eigen::Matrix3d::Identity();
  Q.block<3, 3>(3, 0) = Q.block<3, 3>(0, 3);
  Q.block<3, 3>(3, 3) = (q * dt) * Eigen::Matrix3d::Identity();
  covariance_ = F * covariance_ * F.transpose() + Q;
  t_ = t;
}

void TargetFilter::update(const Eigen::Vector3d& measurement, double t) {
  if (!std::isfinite(t) || !measurement.allFinite()) return;
  if (!valid_) {
    position_ = measurement;
    velocity_.setZero();
    t_ = t;
    covariance_.setZero();
    covariance_.block<3, 3>(0, 0) =
        (parameters_.lateral_sigma_m * parameters_.lateral_sigma_m) * Eigen::Matrix3d::Identity();
    covariance_.block<3, 3>(3, 3) = 4.0 * Eigen::Matrix3d::Identity();
    valid_ = true;
    return;
  }
  if (t - t_ > parameters_.max_gap_s || t <= t_) {
    // 时间倒序或长时间中断：按重新捕获处理。
    reset();
    update(measurement, t);
    return;
  }
  predict_to(t);
  // 测量噪声：沿视线方向大、垂直视线方向小。
  const Eigen::Vector3d direction =
      measurement.norm() > 1e-6 ? measurement.normalized() : Eigen::Vector3d(1, 0, 0);
  const Eigen::Matrix3d los_outer = direction * direction.transpose();
  const double depth_var = parameters_.depth_sigma_m * parameters_.depth_sigma_m;
  const double lateral_var = parameters_.lateral_sigma_m * parameters_.lateral_sigma_m;
  const Eigen::Matrix3d R = depth_var * los_outer +
                            lateral_var * (Eigen::Matrix3d::Identity() - los_outer);
  Matrix6 H = Matrix6::Zero();
  H.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
  const Matrix6 S = H * covariance_ * H.transpose();
  const Eigen::Matrix3d innovation_cov = S.block<3, 3>(0, 0) + R;
  const Eigen::Vector3d innovation = measurement - position_;
  // 鲁棒门限：横向新息过大时视为坏观测，放弃本次更新（只保留预测）。
  const Eigen::Vector3d innovation_lateral =
      innovation - direction * innovation.dot(direction);
  if (parameters_.lateral_outlier_m > 0 &&
      innovation_lateral.norm() > parameters_.lateral_outlier_m)
    return;
  const Eigen::Matrix3d K = covariance_.block<3, 3>(0, 0) * innovation_cov.inverse();
  const Eigen::Vector3d delta_position = K * innovation;
  const Eigen::Matrix3d velocity_gain = covariance_.block<3, 3>(3, 0) * innovation_cov.inverse();
  const Eigen::Vector3d delta_velocity = velocity_gain * innovation;
  position_ += delta_position;
  velocity_ += delta_velocity;
  // Joseph 形式的协方差更新，保持对称正定。
  Matrix6 IKH = Matrix6::Identity();
  IKH.block<3, 6>(0, 0) -= K * H.topRows<3>();
  Matrix6 KRK = Matrix6::Zero();
  KRK.block<3, 3>(0, 0) = K * R * K.transpose();
  covariance_ = IKH * covariance_ * IKH.transpose() + KRK;
  covariance_ = 0.5 * (covariance_ + covariance_.transpose());
}

Eigen::Vector3d TargetFilter::position_at(double dt) const {
  if (!valid_ || !std::isfinite(dt)) return position_;
  return position_ + velocity_ * dt;
}

}  // namespace training
