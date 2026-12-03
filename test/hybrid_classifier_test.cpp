// hybrid 异步分类器离线测试（W4）。
//
// 不依赖 ROS / CUDA / socket / 权重：注入假灯条检测器（固定几何）与假网络检测器
// （在合成图像里找亮条包围盒，返回数字 3、置信 0.92），验证：
//   1) 异步路径的控制调用立即返回 opencv 几何（网络被故意放慢 120 ms 也 <100 ms）；
//   2) 后台 worker 写 TTL 缓存后，下一帧回填 class_id/confidence；
//   3) async=false 的同步回退路径仍立即给出编号（旧行为）；
//   4) 网络返回空 / 抛异常时优雅降级（保留几何、class=-1、worker 只计数不崩溃）；
//   5) shutdown 幂等，关停后不再有新推理。
#include "hybrid_classifier.hpp"

#include <opencv2/imgproc.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {

using training::Armor;
using training::HybridOptions;

std::atomic<int> g_pose_calls{0};
std::atomic<int> g_pose_mode{0};  // 0=正常检测, 1=返回空, 2=抛异常（socket 不可用）
std::atomic<int> g_pose_delay_ms{0};
cv::Rect g_plate{620, 420, 81, 121};

int g_failures = 0;

#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition)) {                                                        \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);        \
      ++g_failures;                                                            \
    }                                                                          \
  } while (0)

double now_ms() {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// 合成一帧：黑底 + 一块装甲板（左右两条亮蓝灯条，中间暗红面板）。
cv::Mat make_frame() {
  cv::Mat image(1080, 1440, CV_8UC3, cv::Scalar(0, 0, 0));
  const cv::Rect plate = g_plate;
  cv::rectangle(image, cv::Rect(plate.x, plate.y, 8, plate.height), cv::Scalar(210, 90, 40),
                cv::FILLED);
  cv::rectangle(image, cv::Rect(plate.x + plate.width - 8, plate.y, 8, plate.height),
                cv::Scalar(210, 90, 40), cv::FILLED);
  cv::rectangle(image,
                cv::Rect(plate.x + 18, plate.y + 10, plate.width - 36, plate.height - 20),
                cv::Scalar(20, 20, 60), cv::FILLED);
  return image;
}

// 假 opencv 灯条检测：直接返回固定四角的装甲板候选（几何分 0.42，class=-1）。
std::vector<Armor> fake_lightbars(const cv::Mat&) {
  Armor armor;
  armor.corners = {cv::Point2f(static_cast<float>(g_plate.x), static_cast<float>(g_plate.y)),
                   cv::Point2f(static_cast<float>(g_plate.x + g_plate.width - 1),
                               static_cast<float>(g_plate.y)),
                   cv::Point2f(static_cast<float>(g_plate.x + g_plate.width - 1),
                               static_cast<float>(g_plate.y + g_plate.height - 1)),
                   cv::Point2f(static_cast<float>(g_plate.x),
                               static_cast<float>(g_plate.y + g_plate.height - 1))};
  armor.class_id = -1;
  armor.confidence = 0.42;
  armor.bar_horizontal = 2.5f;
  return {armor};
}

// 假 pose 网络：阈出 crop 里的亮蓝灯条包围盒，返回"数字 3、置信 0.92"的预测。
std::vector<Armor> fake_pose(const cv::Mat& crop) {
  ++g_pose_calls;
  const int delay = g_pose_delay_ms.load();
  if (delay > 0) std::this_thread::sleep_for(std::chrono::milliseconds(delay));
  const int mode = g_pose_mode.load();
  if (mode == 2) throw std::runtime_error("fake pose backend unavailable");
  if (mode == 1) return {};
  std::vector<cv::Mat> channels;
  cv::split(crop, channels);
  cv::Mat mask;
  cv::threshold(channels[0], mask, 150, 255, cv::THRESH_BINARY);
  std::vector<cv::Point> points;
  cv::findNonZero(mask, points);
  if (points.empty()) return {};
  const cv::Rect box = cv::boundingRect(points);
  if (box.width < 4 || box.height < 4) return {};
  Armor prediction;
  prediction.corners = {
      cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y)),
      cv::Point2f(static_cast<float>(box.x + box.width - 1), static_cast<float>(box.y)),
      cv::Point2f(static_cast<float>(box.x + box.width - 1),
                  static_cast<float>(box.y + box.height - 1)),
      cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y + box.height - 1))};
  prediction.class_id = 3;  // 数字 3；融合实测蓝色后应为 B4(class_id=3)
  prediction.confidence = 0.92;
  prediction.large_armor = false;
  return {prediction};
}

HybridOptions make_options(bool async) {
  HybridOptions options;
  options.async = async;
  options.lightbars = &fake_lightbars;
  options.pose = &fake_pose;
  return options;
}

// 轮询到 predicate 为真（每次重新跑一帧检测，模拟控制循环）。
template <typename Predicate>
bool poll_until(const cv::Mat& frame, const HybridOptions& options, Predicate predicate,
                double timeout_ms, std::vector<Armor>* last = nullptr) {
  const double deadline = now_ms() + timeout_ms;
  while (now_ms() < deadline) {
    std::vector<Armor> armors = training::hybrid_detection(frame, options);
    if (last) *last = armors;
    if (predicate(armors)) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

void test_async_nonblocking_and_backfill() {
  std::printf("[test] async non-blocking + TTL cache backfill\n");
  g_plate = cv::Rect(620, 420, 81, 121);
  g_pose_mode = 0;
  g_pose_delay_ms = 120;  // 故意放慢网络：若控制路径同步推理，单帧会 >120 ms
  g_pose_calls = 0;
  const HybridOptions options = make_options(true);
  const cv::Mat frame = make_frame();

  const double started = now_ms();
  const std::vector<Armor> first = training::hybrid_detection(frame, options);
  const double elapsed = now_ms() - started;
  CHECK(first.size() == 1);
  if (first.size() == 1) {
    CHECK(first[0].class_id == -1);                 // 首帧只有 opencv 几何
    CHECK(first[0].confidence > 0.0);               // 几何分原样保留
  }
  // 控制路径不阻塞：远小于网络的 120 ms 故意延迟。
  CHECK(elapsed < 100.0);
  std::printf("  control path returned in %.2f ms (fake NN delay %d ms)\n", elapsed,
              g_pose_delay_ms.load());

  std::vector<Armor> last;
  const bool backfilled = poll_until(
      frame, options,
      [](const std::vector<Armor>& armors) {
        return armors.size() == 1 && armors[0].class_id >= 0;
      },
      2000.0, &last);
  CHECK(backfilled);
  if (backfilled) {
    CHECK(last[0].class_id == 3);                   // 数字 3 + 实测蓝 => class 3
    CHECK(last[0].confidence > 0.5);                // 网络置信度被回填
  }
  const training::HybridStats stats = training::hybrid_classifier_stats();
  CHECK(stats.enabled);
  CHECK(stats.async);
  CHECK(stats.worker_done >= 1);
  CHECK(stats.worker_verified >= 1);
  CHECK(stats.cache_verified >= 1);
  CHECK(g_pose_calls.load() >= 1);

  // 缓存命中后，连续两帧都不应再触发新的网络调用（每帧只查缓存）。
  const int calls_before = g_pose_calls.load();
  const std::vector<Armor> cached_a = training::hybrid_detection(frame, options);
  const std::vector<Armor> cached_b = training::hybrid_detection(frame, options);
  CHECK(cached_a.size() == 1 && cached_a[0].class_id == 3);
  CHECK(cached_b.size() == 1 && cached_b[0].class_id == 3);
  CHECK(g_pose_calls.load() == calls_before);
  g_pose_delay_ms = 0;
}

void test_sync_fallback() {
  std::printf("[test] RM_HYBRID_ASYNC=0 sync fallback\n");
  g_plate = cv::Rect(200, 200, 81, 121);  // 与上一测试不同板，避免缓存命中
  g_pose_mode = 0;
  g_pose_delay_ms = 0;
  g_pose_calls = 0;
  const HybridOptions options = make_options(false);
  const cv::Mat frame = make_frame();
  const std::vector<Armor> armors = training::hybrid_detection(frame, options);
  CHECK(armors.size() == 1);
  if (armors.size() == 1) {
    CHECK(armors[0].class_id == 3);  // 同步路径当帧立即回填
    CHECK(armors[0].confidence > 0.5);
  }
  CHECK(g_pose_calls.load() == 1);  // 一次 crop 就确认，不再花预算
  const training::HybridStats stats = training::hybrid_classifier_stats();
  CHECK(!stats.async);
  CHECK(stats.cache_verified == 0);
}

void test_rejected_cache_when_nn_finds_nothing() {
  std::printf("[test] rejected TTL cache when NN returns no candidate\n");
  g_plate = cv::Rect(900, 700, 81, 121);
  g_pose_mode = 1;  // 网络返回空 => 不得伪称编号
  g_pose_delay_ms = 0;
  g_pose_calls = 0;
  const HybridOptions options = make_options(true);
  const cv::Mat frame = make_frame();
  const std::vector<Armor> first = training::hybrid_detection(frame, options);
  CHECK(first.size() == 1);
  if (first.size() == 1) CHECK(first[0].class_id == -1);
  // 等 worker 把"未确认"写进 rejected 缓存（TTL 300 ms），下一帧命中后仍 class=-1。
  std::vector<Armor> last;
  const bool rejected_hit = poll_until(
      frame, options,
      [](const std::vector<Armor>&) {
        const training::HybridStats current = training::hybrid_classifier_stats();
        return current.cache_rejected > 0;
      },
      1000.0, &last);
  CHECK(rejected_hit);
  if (!last.empty()) CHECK(last[0].class_id == -1);
  CHECK(training::hybrid_classifier_stats().worker_done >= 1);
}

void test_graceful_degrade_on_backend_error() {
  std::printf("[test] graceful degrade when pose backend throws\n");
  g_plate = cv::Rect(500, 850, 81, 121);
  g_pose_mode = 2;  // socket 断连 / 服务端异常
  g_pose_delay_ms = 0;
  const unsigned long long errors_before =
      static_cast<unsigned long long>(training::hybrid_classifier_stats().worker_errors);
  const HybridOptions options = make_options(true);
  const cv::Mat frame = make_frame();
  const std::vector<Armor> first = training::hybrid_detection(frame, options);
  CHECK(first.size() == 1);  // 控制路径仍返回 opencv 几何
  if (first.size() == 1) CHECK(first[0].class_id == -1);
  const bool error_seen = poll_until(
      frame, options,
      [](const std::vector<Armor>&) {
        return training::hybrid_classifier_stats().worker_errors > 0;
      },
      1000.0);
  CHECK(error_seen);
  CHECK(static_cast<unsigned long long>(training::hybrid_classifier_stats().worker_errors) >
        errors_before);
  g_pose_mode = 0;
}

void test_shutdown_is_idempotent() {
  std::printf("[test] shutdown idempotent + no inference afterwards\n");
  g_plate = cv::Rect(1100, 300, 81, 121);
  g_pose_mode = 0;
  g_pose_delay_ms = 0;
  const int calls_before = g_pose_calls.load();
  training::hybrid_classifier_shutdown();  // 正常退出路径（处理器析构里也会调一次）
  training::hybrid_classifier_shutdown();  // 幂等
  const HybridOptions options = make_options(true);
  const cv::Mat frame = make_frame();
  const std::vector<Armor> armors = training::hybrid_detection(frame, options);
  CHECK(armors.size() == 1);  // 关停后仍返回几何（优雅降级）
  if (armors.size() == 1) CHECK(armors[0].class_id == -1);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK(g_pose_calls.load() == calls_before);  // 不再有新推理
  CHECK(training::hybrid_classifier_stats().submitted == 0);
}

}  // namespace

int main() {
  test_async_nonblocking_and_backfill();
  test_sync_fallback();
  test_rejected_cache_when_nn_finds_nothing();
  test_graceful_degrade_on_backend_error();
  test_shutdown_is_idempotent();
  if (g_failures == 0) {
    std::printf("hybrid_classifier_test: all checks passed\n");
    return 0;
  }
  std::printf("hybrid_classifier_test: %d check(s) FAILED\n", g_failures);
  return 1;
}
