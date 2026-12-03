#pragma once
#include "lessons.hpp"
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace training {
std::vector<Armor> lesson03_lightbars(const cv::Mat& image);

struct ProcessedFrame {
  std::uint64_t sequence = 0;
  SensorData input;
  std::vector<Armor> armors;
  TrackingState tracking;
  Command command;
  // 本帧是否用 ROI 低阈值兜底重检过（诊断用）。
  bool roi_recovery = false;
  // 本帧是否用神经网络 ROI 兜底检测（模型2 控制链路，诊断用）。
  bool nn_fallback = false;
  double processing_ms = 0;
  // W3 发布延迟诊断时间戳：
  //   processed_at = 解算结束时刻（processing_ms 计时终点）；
  //   completed_at = 结果就绪（日志写完、放入完成槽）时刻。
  // 主循环用"now - completed_at"统计主循环等待（应接近 0），
  // 用"now - processed_at"统计"解算完成→发布"端到端延迟。
  TimePoint processed_at{};
  TimePoint completed_at{};
  std::string error;
};

class RealtimeProcessor {
 public:
  explicit RealtimeProcessor(CameraCalibration calibration);
  ~RealtimeProcessor();
  void submit(std::uint64_t sequence, const SensorData& input);
  // 现场仿真窗口分辨率可能与 YAML 不同：按实际图像尺寸更新标定里的宽高，
  // 避免选板中心锚点与角点边界仍按旧分辨率计算。
  void set_resolution(unsigned width, unsigned height);
  std::shared_ptr<const ProcessedFrame> latest() const;
  // W3：阻塞等待"比 known_sequence 更新"的处理结果，用于解除主循环的
  // "先 read() 等下一帧再取 latest()"的发布等待（最多一整帧 ≈ 16.7 ms）。
  // 语义：
  //   * 有更新结果 → 立即返回（处理器线程完成时 notify_all）；
  //   * 没有在途任务 → 立即返回 nullptr（不加无谓延迟，便于主循环快速回到 read）；
  //   * 超时或已 stop → 返回 nullptr。
  // 非阻塞的 latest() 保留给回退路径（RM_PUBLISH_WAKE=0）。
  std::shared_ptr<const ProcessedFrame> wait_latest(std::uint64_t known_sequence,
                                                    std::chrono::milliseconds timeout);
  std::uint64_t overwritten() const;
  void stop();

 private:
  struct Job {
    std::uint64_t sequence;
    SensorData input;
  };
  void run();
  CameraCalibration calibration_;
  TrackingState tracking_;
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  std::condition_variable completed_cv_;
  std::optional<Job> pending_;
  std::shared_ptr<const ProcessedFrame> completed_;
  // submit 之后到结果完成为 true：wait_latest 只在"确实在算"时阻塞。
  bool in_flight_ = false;
  bool stopping_ = false;
  std::uint64_t overwritten_ = 0;
  // 指令低通（yaw+pitch，α=0.45，τ≈30 ms）。单目 PnP 的横向噪声会让静止靶的
  // yaw 指令逐帧跳 0.017 rad（3 m 上 5 cm），云台追不动，"云台到位"门控实测
  // 失败 14–18%，射速从 10 Hz 掉到 6–7.5 Hz。低通把指令抖动压到门控容差内；
  // 对运动目标（旋转靶 yaw 速率 ~0.09 rad/s）引入的滞后只有 ~0.002 rad。
  double cmd_yaw_ = 0;
  double cmd_pitch_ = 0;
  bool cmd_valid_ = false;
  std::thread thread_;
};
}  // namespace training
