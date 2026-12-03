#include "realtime_processor.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>

// W3 回归测试：完成驱动发布（RealtimeProcessor::wait_latest）的语义。
// 验证"解算完成即唤醒、无在途任务不空等、不重复消费同一结果、stop() 立即唤醒"，
// 这些性质是主循环不再用"先 read() 等下一帧再取 latest()"发布指令的前提。
// 只依赖 RealtimeProcessor 本身（不需要 ROS 节点/仿真器/GPU）。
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

double ms_since(TimePoint t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

CameraCalibration camera() {
  CameraCalibration c;
  c.width = 64;
  c.height = 48;
  c.matrix = (cv::Mat_<double>(3, 3) << 50, 0, 32, 0, 50, 24, 0, 0, 1);
  c.distortion = cv::Mat::zeros(1, 5, CV_64F);
  return c;
}

SensorData frame(int index, int rows = 48, int cols = 64) {
  SensorData data;
  data.image = cv::Mat::zeros(rows, cols, CV_8UC3);
  data.timestamp = Clock::now();
  data.ros_stamp_ns = index;
  data.imu_q = Eigen::Quaterniond::Identity();
  data.bullet_speed = 10.0;
  return data;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: realtime_processor_publish_test <configs/lesson04.yaml>\n";
    return 2;
  }
  // RealtimeProcessor 构造时按 RM_TRACKING_CONFIG 加载跟踪参数（默认相对路径在
  // ctest 的构建目录下找不到）；这里显式指定仓库内的配置。
  setenv("RM_TRACKING_CONFIG", argv[1], 1);
  cv::setNumThreads(2);
  // 环境里可能残留 A/B 开关；本测试只关心发布等待语义，清掉与跟踪相关的覆盖项。
  unsetenv("RM_MESH_REFINEMENT");
  unsetenv("RM_MESH_REFINE_MAX_ITERATIONS");
  unsetenv("RM_MESH_REFINE_CANDIDATES");
  unsetenv("RM_MESH_REFINE_SKIP_FRAMES");
  RealtimeProcessor processor(camera());

  // 1) 没有在途任务：立即返回 nullptr（主循环不会空等）。
  {
    const auto started = Clock::now();
    const auto none = processor.wait_latest(0, std::chrono::milliseconds(200));
    check(!none, "wait without submit returns nullptr");
    check(ms_since(started) < 200.0, "wait without submit is non-blocking");
  }

  // 2) submit 后阻塞等待：完成即返回，完成→唤醒延迟远小于一帧。
  {
    processor.submit(1, frame(1));
    const auto result = processor.wait_latest(0, std::chrono::milliseconds(2000));
    check(result && result->sequence == 1, "submit then wait returns the result");
    if (result) {
      check(result->processed_at != TimePoint{} && result->completed_at != TimePoint{},
            "processed_at/completed_at are stamped");
      check(result->completed_at >= result->processed_at, "completed_at >= processed_at");
      // 宽松上界：只验证"由完成事件唤醒"，不把偶发调度抖动当失败。
      check(ms_since(result->completed_at) < 100.0,
            "wake latency result_ready->return small (<100ms)");
    }
  }

  // 3) 同一 known_sequence：不重复返回同一结果，也不阻塞。
  {
    const auto started = Clock::now();
    const auto again = processor.wait_latest(1, std::chrono::milliseconds(200));
    check(!again, "same known_sequence returns nullptr");
    check(ms_since(started) < 200.0, "same known_sequence is non-blocking");
  }

  // 4) 快速覆盖提交：返回任一更新结果，序列号单调递增。
  {
    std::uint64_t known = 1;
    for (int i = 2; i <= 6; ++i) processor.submit(static_cast<std::uint64_t>(i), frame(i));
    const auto result = processor.wait_latest(known, std::chrono::milliseconds(2000));
    check(result && result->sequence > known, "overwrite burst returns a newer result");
    if (result) known = result->sequence;
    for (int i = 0; i < 5; ++i) {
      const auto next = processor.wait_latest(known, std::chrono::milliseconds(50));
      if (!next) break;
      check(next->sequence > known, "subsequent results are monotonic");
      known = next->sequence;
    }
  }

  // 5) 有在途任务时 stop() 必须立刻唤醒 wait_latest（退出路径不会卡到超时）。
  {
    std::uint64_t known = 6;
    while (const auto drained = processor.wait_latest(known, std::chrono::milliseconds(0)))
      known = drained->sequence;
    processor.submit(known + 1, frame(static_cast<int>(known + 1), 1080, 1440));
    std::thread stopper([&] {
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
      processor.stop();
    });
    const auto started = Clock::now();
    const auto result = processor.wait_latest(known, std::chrono::milliseconds(2000));
    const double elapsed = ms_since(started);
    stopper.join();
    check(elapsed < 1000.0, "stop() wakes waiter promptly even while in flight");
    (void)result;
  }

  std::cout << (failures == 0 ? "ALL PASS" : "FAILURES") << " failures=" << failures << "\n";
  return failures == 0 ? 0 : 1;
}
