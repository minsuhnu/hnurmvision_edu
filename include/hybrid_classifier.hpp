#pragma once
#include "types.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace training {

// hybrid 检测 = opencv 灯条几何 + 640 pose 网络的"装甲板编号"分类。
//
// 关键事实（审计 + 验收报告 §5/§6）：编号/置信度在控制链路里**没有任何消费者** ——
// lesson04_tracking.cpp:602-605 的关联只要求大/小板一致、不要求 class_id；主程序
// 只在预览/日志里用它。所以网络分类完全可以离开控制路径。
//
// 本模块（W4 异步分类）的做法：
//   * 控制路径调用 hybrid_detection()：只跑 opencv 几何检测 + 查 TTL 缓存，立即返回
//     （数量/顺序/角点与 opencv 检测完全一致）；未命中时把候选投递给后台单 worker。
//   * 后台 worker：对"最新一帧"的候选跑多尺度 crop + detect_pose + 颜色融合 + 几何
//     防误检，把结果写进 TTL 缓存（verified 2 s / rejected 300 ms，沿用旧语义）。
//   * 后续帧命中缓存时回填 class_id/confidence，只影响预览/日志/证据，不阻塞控制。
//
// 它同时保持"hybrid 是可插拔 NN 编号"的答辩价值：RM_HYBRID_LOG 证据日志仍逐候选
// 记录网络编号/置信度/outcome（可能滞后 1-2 帧），并标注来源（cache/nn）。
//
// 回退：RM_HYBRID_ASYNC=0（或 configs/simulation.yaml 的 detection.hybrid_async: false）
// 退回旧的同步路径（每帧立即推理、控制路径阻塞），用于现场回退与 A/B 对照。

struct HybridOptions {
  // false = 旧同步路径（未命中缓存时在控制线程立即推理，行为与改动前一致）。
  bool async = true;
  // 沿用旧 TTL 缓存语义（verified 2 s / rejected 300 ms，按灯条颜色 + 同板轨迹匹配）。
  bool reuse_classification = true;
  int inference_budget = 3;      // 每帧最多 detect_pose 次数（旧默认 3）
  double min_confidence = 0.55;  // 确认编号所需最低类分数（旧默认 0.55）
  double min_margin = 0.10;      // 与次优类的 margin（旧默认 0.10）
  std::array<double, 4> crop_scales{3.75, 7.0, 9.5, 6.0};
  // 可选 crop 预处理（RM_HYBRID_CLAHE 打开时用 CLAHE）；nullptr = 原图。
  cv::Mat (*prepare_crop)(const cv::Mat& crop) = nullptr;
  // 基础几何检测器（opencv 灯条配对），实现位于 lesson03_detection.cpp。
  std::vector<Armor> (*lightbars)(const cv::Mat& image) = nullptr;
  // 640 pose 网络数字检测器，实现位于 lesson03_detection.cpp。
  // 做成函数指针是为了让离线单测能注入假检测器（不依赖 CUDA/socket/权重）。
  std::vector<Armor> (*pose)(const cv::Mat& image) = nullptr;
};

// 最近一帧 hybrid 检测的"编号来源"统计；写 aim 日志标注来源、排查缓存/worker 行为用。
struct HybridStats {
  bool enabled = false;    // 本帧是否走了 hybrid 检测
  bool async = false;      // 本帧是否走异步路径
  int cache_verified = 0;  // 命中 verified TTL 缓存并回填编号的候选数
  int cache_rejected = 0;  // 命中 rejected TTL 缓存（编号仍未知）的候选数
  int submitted = 0;       // 本帧投递给后台 worker 的候选数
  int skipped = 0;         // 未缓存且未投递（颜色未知 / 网络未配置 / 已关停）
  std::uint64_t worker_done = 0;      // 累计完成的推理任务数
  std::uint64_t worker_verified = 0;  // 累计确认编号数
  std::uint64_t worker_dropped = 0;   // 累计被更新帧覆盖的待处理任务数
  std::uint64_t worker_errors = 0;    // 累计推理/服务端错误数（socket 断连等）
  double last_nn_ms = 0;              // 最近一次任务推理耗时（毫秒）
};

// 最近一帧 + 累计统计快照（线程安全）。
HybridStats hybrid_classifier_stats();
// 关停后台 worker（join，幂等）。主进程停止处理器线程后调用，保证正常退出。
void hybrid_classifier_shutdown();
// RM_HYBRID_CLAHE 门控的 CLAHE 预处理；默认关闭时原样返回（检测输出逐位不变）。
cv::Mat hybrid_prepare_crop(const cv::Mat& crop);

// hybrid 检测入口。始终返回 opencv 几何（数量/顺序与 opencv 检测一致），
// class_id/confidence 为 -1/几何分，或 TTL 缓存回填的网络编号/置信度。
// async=true 时控制路径不做任何 detect_pose 推理。
std::vector<Armor> hybrid_detection(const cv::Mat& image, const HybridOptions& options);

}  // namespace training
