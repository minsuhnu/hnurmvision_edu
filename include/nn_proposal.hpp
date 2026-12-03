#pragma once

// ROI 内的神经网络关键点检测（模型2 的控制链路入口）。
//
// 背景：全帧 640 推理在 4.5 m 小装甲板上只有 ~16x8 px（1440x1080 → 640 缩放
// 0.444），网络无法响应；而围绕"整车模型预测的板心"裁一个 100–320 px 的 ROI
// 再 letterbox 到 640，能把板放大 2–4 倍。本模块只做"给定 ROI 列表 → 返回全图
// 像素坐标的装甲板"，供控制链路在几何检测为空时兜底；不做任何状态管理，
// 线程安全（pose_forward 内部有互斥锁）。

#include <opencv2/core.hpp>
#include <vector>

#include "types.hpp"

namespace training {

struct NnProposalOptions {
  int input_size = 640;
  float score_threshold = 0.25f;   // 模型置信度门限
  int min_roi_px = 96;             // ROI 边长下限（像素）
  int max_roi_px = 320;            // ROI 边长上限
  double margin_ratio = 0.9;       // ROI 半边长 = plate_width_px * (0.5 + margin_ratio)
  int max_rois = 4;
  double min_confidence = 0.30;    // 返回结果的最小置信度
  double max_center_offset_ratio = 0.55;  // 板心相对 ROI 允许的横向偏移比例
};

// pose 后端是否已配置（RM_POSE_SOCKET 或 RM_POSE_MODEL 指向可读模型）。
bool nn_pose_available();

// 对每个 ROI 裁图 + letterbox + 前向 + 解码，返回全图像素坐标的装甲板。
// 只保留板心落在 ROI 内（并按 max_center_offset_ratio 限制横向偏移）的候选。
std::vector<Armor> detect_pose_roi(const cv::Mat& image, const std::vector<cv::Rect>& rois,
                                   const NnProposalOptions& options);

}  // namespace training
