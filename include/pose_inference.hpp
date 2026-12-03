#pragma once
#include <opencv2/core.hpp>
#include <vector>

namespace training {
// RM_POSE_SOCKET selects the local CUDA worker; otherwise use the existing CPU ONNX backend.
std::vector<cv::Mat> pose_forward(const cv::Mat& blob);
// 网络后端是否已配置（RM_POSE_SOCKET 非空，或 RM_POSE_MODEL 指向可读文件）。
// hybrid 异步分类用它决定"启动配置错误保留旧同步 fail-closed 语义"还是"运行期
// socket/服务端不可用时走优雅降级"。
bool pose_backend_configured();
}
