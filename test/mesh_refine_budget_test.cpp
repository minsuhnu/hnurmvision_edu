#include "lessons.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

// W3 回归测试：网格精修降本旋钮（mesh_refine_max_iterations）的"近似等价"证据。
// 默认值（20 次迭代 / 全部候选 / 每帧）保持改动前行为；本测试证明把它降到 6 次时：
//   1) 单帧跟踪耗时显著下降（默认应至少是 6 次的 ~1.4 倍）；
//   2) 板心位姿逐帧偏差远小于噪声尺度（p90 < 2 mm，按合成 3.5 m 小板实测 <0.3 mm）；
//   3) 跟踪连续性与网格精修成功率不退化。
// 合成角点由 config 的灯条 AABB 端点经已知位姿投影 + 确定性噪声生成，纯 CPU、无 ROS。
using namespace training;

namespace {
int failures = 0;

void check(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL " << message << "\n";
    ++failures;
  } else {
    std::cout << "PASS " << message << "\n";
  }
}

TimePoint at(double t) {
  return TimePoint(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(t)));
}

float noise(unsigned& state, float amp) {
  state = state * 1664525u + 1013904223u;
  const float unit = static_cast<float>((state >> 8) & 0xFFFF) / 65535.0f;
  return (unit * 2.0f - 1.0f) * amp;
}

struct Sample {
  Armor armor;
  TimePoint time;
  Eigen::Vector3d gt_position;
};

CameraCalibration camera() {
  CameraCalibration c;
  c.width = 1440;
  c.height = 1080;
  c.matrix = (cv::Mat_<double>(3, 3) << 1303.6753236814714, 0, 720, 0, 1303.6753236814714, 540, 0,
              0, 1);
  c.distortion = cv::Mat::zeros(1, 5, CV_64F);
  c.camera_to_gimbal << 0.0, 0.4226182617, 0.9063077870, -1.0, 0.0, 0.0, 0.0, -0.9063077870,
      0.4226182617;
  c.camera_to_gimbal_translation << -0.0393, 0.0002, 0.0930;
  return c;
}

// 合成"3.5 m、绕相机 y 轴缓慢旋转的小板"序列：角点 = 模型 AABB 端点投影 + ±0.2 px 噪声。
std::vector<Sample> sequence(const TrackingState& tracking, const CameraCalibration& c, int frames) {
  std::vector<Sample> out;
  out.reserve(frames);
  const auto& points = tracking.parameters.models[0]->prototype.points;
  const Eigen::Vector3d offset = c.camera_to_gimbal_translation;
  unsigned seed = 12345;
  for (int i = 0; i < frames; ++i) {
    const double t = 1.0 + i * (1.0 / 60.0);
    const double yaw = 0.35 * std::sin(2 * kPi * 0.4 * (t - 1.0));
    const Eigen::Matrix3d R_cam_obj =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Vector3d t_cam(0.15 * std::sin(2 * kPi * 0.6 * (t - 1.0)), 0.0, 3.5);
    std::vector<cv::Point3d> object;
    for (const auto& p : points) object.push_back(p.object_point_m);
    cv::Matx33d rotation;
    for (int r = 0; r < 3; ++r)
      for (int col = 0; col < 3; ++col) rotation(r, col) = R_cam_obj(r, col);
    cv::Vec3d rvec;
    cv::Rodrigues(cv::Mat(rotation), rvec);
    std::vector<cv::Point2d> uv;
    cv::projectPoints(object, rvec, cv::Vec3d(t_cam.x(), t_cam.y(), t_cam.z()), c.matrix,
                      c.distortion, uv);
    Armor armor;
    for (int k = 0; k < 4; ++k)
      armor.corners[k] = cv::Point2f(static_cast<float>(uv[k].x + noise(seed, 0.2)),
                                     static_cast<float>(uv[k].y + noise(seed, 0.2)));
    armor.class_id = 1;
    armor.confidence = 1;
    out.push_back({armor, at(t), c.camera_to_gimbal * t_cam + offset});
  }
  return out;
}

TrackingState load(const std::string& path) {
  auto state = load_tracking_state(path);
  // 合成板法线在参考系里的 z 分量：让安装角先验与合成几何一致，网格精修才可观测
  // （现实中 config 的 expected_model_normal_z 就是按真实仿真几何标定的）。
  state.parameters.expected_model_normal_z = 0.4226182617;
  return state;
}

struct Run {
  std::vector<double> frame_ms;
  std::vector<Eigen::Vector3d> positions;
  int tracked = 0;
  int mesh_used = 0;
  int frames = 0;
};

Run run(const std::string& path, const CameraCalibration& c, const std::vector<Sample>& samples) {
  auto state = load(path);
  Run out;
  for (const auto& sample : samples) {
    const auto started = Clock::now();
    const auto target = lesson04_tracking({sample.armor}, sample.time,
                                          Eigen::Quaterniond::Identity(), c, state);
    out.frame_ms.push_back(
        std::chrono::duration<double, std::milli>(Clock::now() - started).count());
    out.positions.push_back(state.target ? state.target->position : Eigen::Vector3d::Zero());
    ++out.frames;
    if (target) ++out.tracked;
    if (state.mesh_refinement_used) ++out.mesh_used;
  }
  return out;
}

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  return v.empty() ? 0.0 : v[v.size() / 2];
}
}  // namespace

int main(int argc, char** argv) {
  try {
    cv::setNumThreads(2);
    if (argc != 2) throw std::runtime_error("need path to configs/lesson04.yaml");
    const std::string path = argv[1];
    const CameraCalibration c = camera();
    unsetenv("RM_MESH_REFINEMENT");
    unsetenv("RM_MESH_REFINE_MAX_ITERATIONS");
    unsetenv("RM_MESH_REFINE_CANDIDATES");
    unsetenv("RM_MESH_REFINE_SKIP_FRAMES");

    std::vector<Sample> samples;
    {
      auto state = load(path);
      samples = sequence(state, c, 60);
    }
    // 默认配置（20 次迭代 / 全部候选 / 每帧）= 改动前行为。
    const Run baseline = run(path, c, samples);
    // 降本配置：6 次迭代。通过环境变量打开，验证 env 覆盖链路可用。
    setenv("RM_MESH_REFINE_MAX_ITERATIONS", "6", 1);
    const Run tuned = run(path, c, samples);
    unsetenv("RM_MESH_REFINE_MAX_ITERATIONS");

    check(baseline.frames == 60 && tuned.frames == 60, "both runs consumed the whole sequence");
    check(baseline.mesh_used >= 55, "default run uses mesh refinement on (nearly) every frame");
    check(tuned.mesh_used >= 55, "tuned run still uses mesh refinement on (nearly) every frame");
    check(baseline.tracked >= 55 && tuned.tracked >= 55, "both configs keep tracking the target");
    const double baseline_median = median(baseline.frame_ms);
    const double tuned_median = median(tuned.frame_ms);
    std::cout << "baseline_median_ms=" << baseline_median << " tuned_median_ms=" << tuned_median
              << " ratio=" << (baseline_median > 0 ? tuned_median / baseline_median : 0) << "\n";
    check(tuned_median < 0.80 * baseline_median,
          "6 iterations are at least 20% cheaper than the 20-iteration default");
    // 位姿近似：逐帧板心偏差（仅比较两配置都有目标的帧）。
    std::vector<double> deltas;
    for (std::size_t i = 0; i < samples.size(); ++i) {
      if (baseline.positions[i].isZero(1e-9) || tuned.positions[i].isZero(1e-9)) continue;
      deltas.push_back((baseline.positions[i] - tuned.positions[i]).norm() * 1000.0);
    }
    check(!deltas.empty(), "pose comparison has comparable frames");
    const double p90 = deltas.empty() ? 1e9 : [&] {
      std::vector<double> sorted = deltas;
      std::sort(sorted.begin(), sorted.end());
      return sorted[std::min(sorted.size() - 1, sorted.size() * 9 / 10)];
    }();
    std::cout << "pose_delta_p50_mm=" << (deltas.empty() ? 0.0 : median(deltas))
              << " p90_mm=" << p90 << " max_mm=" << (deltas.empty() ? 0.0 : *std::max_element(deltas.begin(), deltas.end()))
              << "\n";
    check(p90 < 2.0, "6-iteration pose differs <2 mm at p90 (noise-scale approximation)");
    check(deltas.empty() || *std::max_element(deltas.begin(), deltas.end()) < 10.0,
          "6-iteration pose differs <10 mm worst case");
    std::cout << (failures == 0 ? "ALL PASS" : "FAILURES") << " failures=" << failures << "\n";
    return failures == 0 ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "FAIL " << error.what() << "\n";
    return 1;
  }
}
