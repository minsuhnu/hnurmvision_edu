#include "lessons.hpp"
#include "io_context.hpp"
#include "realtime_processor.hpp"
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }
using training::Armor;

std::string class_name(int id) {
  static const std::array<const char*, 14> names{
      "B1", "B2", "B3", "B4", "B5", "BO", "BS", "R1", "R2", "R3", "R4", "R5", "RO", "RS"};
  return id >= 0 && id < static_cast<int>(names.size()) ? names[id] : "UNKNOWN";
}
void text_line(cv::Mat& image, const std::string& text, int y,
               const cv::Scalar& color = cv::Scalar(235, 235, 235)) {
  cv::putText(image, text, {28, y}, cv::FONT_HERSHEY_SIMPLEX, 0.62, color, 1, cv::LINE_AA);
}
cv::Rect bounds(const Armor& armor) {
  return cv::boundingRect(std::vector<cv::Point2f>(armor.corners.begin(), armor.corners.end()));
}
bool blue_lamps(const cv::Mat& image, const Armor& armor) {
  double difference = 0;
  for (int side : {0, 1}) {
    cv::LineIterator pixels(image, armor.corners[side], armor.corners[side == 0 ? 3 : 2], 8);
    for (int k = 0; k < pixels.count; ++k, ++pixels) {
      const auto* value = *pixels;
      difference += static_cast<int>(value[0])-value[2];
    }
  }
  return difference > 0;
}
std::vector<Armor> verified_current_lights(const cv::Mat& image, const std::vector<Armor>& lights,
                                          const std::vector<Armor>& predictions) {
  std::vector<Armor> verified;
  std::vector<bool> used(predictions.size(), false);
  for (auto light : lights) {
    const auto plate = bounds(light);
    const bool blue = blue_lamps(image, light);
    double best_overlap = 0.5;
    int selected = -1;
    for (std::size_t i = 0; i < predictions.size(); ++i) {
      if (used[i] || predictions[i].class_id < 0 || (predictions[i].class_id < 7) != blue) continue;
      const auto predicted = bounds(predictions[i]);
      const double intersection = (plate & predicted).area();
      const double overlap = intersection/(plate.area()+predicted.area()-intersection);
      if (overlap > best_overlap) { best_overlap = overlap; selected = static_cast<int>(i); }
    }
    if (selected >= 0) {
      used[selected] = true;
      light.class_id = predictions[selected].class_id;
      light.confidence = predictions[selected].confidence;
      verified.push_back(light);  // Corners are measured on the current image, not copied from an old result.
    }
  }
  return verified;
}
std::vector<Armor> align_pose(const training::ProcessedFrame& source, const cv::Mat& current) {
  if (source.input.image.size() != current.size() || source.armors.empty()) return {};
  cv::Mat before, after;
  cv::cvtColor(source.input.image, before, cv::COLOR_BGR2GRAY);
  cv::cvtColor(current, after, cv::COLOR_BGR2GRAY);
  std::vector<cv::Point2f> original, moved, back;
  for (const auto& armor : source.armors)
    original.insert(original.end(), armor.corners.begin(), armor.corners.end());
  std::vector<uchar> forward_ok, backward_ok;
  std::vector<float> errors, back_errors;
  cv::calcOpticalFlowPyrLK(before, after, original, moved, forward_ok, errors);
  cv::calcOpticalFlowPyrLK(after, before, moved, back, backward_ok, back_errors);
  std::vector<Armor> aligned;
  for (std::size_t i = 0; i < source.armors.size(); ++i) {
    auto armor = source.armors[i];
    bool valid = true;
    for (int k = 0; k < 4; ++k) {
      const auto j = i*4+k;
      const auto point = moved[j];
      valid = valid && forward_ok[j] && backward_ok[j] && errors[j] < 25 &&
              cv::norm(back[j]-original[j]) < 2 && std::isfinite(point.x+point.y) &&
              point.x >= 0 && point.x < current.cols && point.y >= 0 && point.y < current.rows;
      armor.corners[k] = point;
    }
    const std::vector<cv::Point2f> polygon(armor.corners.begin(), armor.corners.end());
    if (valid && cv::isContourConvex(polygon) && cv::contourArea(polygon) > 4) aligned.push_back(armor);
  }
  return aligned;
}
void log_detection(std::ofstream& log, const training::ProcessedFrame& result) {
  if (!log.is_open()) return;
  const double timestamp = std::chrono::duration<double>(training::Clock::now().time_since_epoch()).count();
  log << "{\"t\":" << timestamp << ",\"frame\":" << result.sequence
      << ",\"processing_ms\":" << result.processing_ms << ",\"detections\":[";
  for (std::size_t i = 0; i < result.armors.size(); ++i) {
    if (i) log << ',';
    const auto& armor = result.armors[i];
    log << "{\"class_id\":" << armor.class_id << ",\"confidence\":" << armor.confidence
        << ",\"large\":" << (armor.large_armor ? 1 : 0)
        << ",\"bar_h\":" << armor.bar_horizontal << ",\"bar_v\":" << armor.bar_vertical
        << ",\"bar_a\":" << armor.bar_alignment << ",\"corners\":[";
    for (int k = 0; k < 4; ++k) {
      if (k) log << ',';
      log << '[' << armor.corners[k].x << ',' << armor.corners[k].y << ']';
    }
    log << "]}";
  }
  log << "]}\n";
}
// 可选的原始图像落盘（仅离线分析/数据集采集，默认关闭）。后台线程有界队列，
// 队列满时丢弃旧帧，避免影响实时处理。
class ImageDumper {
 public:
  ImageDumper() {
    const char* directory = std::getenv("RM_IMAGE_DUMP");
    if (!directory) return;
    directory_ = directory;
    const char* every = std::getenv("RM_IMAGE_EVERY");
    every_ = every ? std::max(1, std::atoi(every)) : 2;
    const char* quality = std::getenv("RM_IMAGE_QUALITY");
    quality_ = quality ? std::clamp(std::atoi(quality), 50, 100) : 90;
    std::filesystem::create_directories(directory_);
    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, quality_};
    jpeg_params_ = params;
    worker_ = std::thread([this] { run(); });
  }
  ~ImageDumper() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    ready_.notify_one();
    if (worker_.joinable()) worker_.join();
  }
  ImageDumper(const ImageDumper&) = delete;
  ImageDumper& operator=(const ImageDumper&) = delete;

  void submit(std::int64_t stamp_ns, const cv::Mat& image) {
    if (directory_.empty() || image.empty()) return;
    if (skip_++ % every_ != 0) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (queue_.size() >= 8) {
        queue_.pop_front();
        ++dropped_;
      }
      queue_.push_back({stamp_ns, image.clone()});
    }
    ready_.notify_one();
  }
  bool active() const { return !directory_.empty(); }

 private:
  struct Frame {
    std::int64_t stamp_ns;
    cv::Mat image;
  };
  void run() {
    while (true) {
      Frame frame;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
        if (stopping_ && queue_.empty()) return;
        frame = std::move(queue_.front());
        queue_.pop_front();
      }
      const std::string path = directory_ + "/" + std::to_string(frame.stamp_ns) + ".jpg";
      cv::imwrite(path, frame.image, jpeg_params_);
      ++written_;
    }
  }
  std::string directory_;
  int every_ = 2;
  int quality_ = 90;
  std::vector<int> jpeg_params_;
  std::size_t skip_ = 0;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Frame> queue_;
  std::thread worker_;
  bool stopping_ = false;
  std::size_t written_ = 0;
  std::size_t dropped_ = 0;
};
}

int main(int argc, char** argv) {
  cv::setNumThreads(2);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  const auto config = training::load_config(argc > 1 ? argv[1] : "configs/simulation.yaml");
  const auto calibration = training::load_calibration(config);
  training::DetectionOptions detection;
  detection.max_bar_ratio = config.detection_max_bar_ratio;
  detection.prefer_adjacent = config.detection_prefer_adjacent;
  training::configure_detection(detection);
  training::io::IoContext devices{config};
  training::RealtimeProcessor processor(calibration);
  ImageDumper image_dumper;
  const std::string backend = std::getenv("RM_DETECTOR") ? std::getenv("RM_DETECTOR") : "opencv";
  const bool model_score = backend != "opencv";
  const bool cuda = model_score && std::getenv("RM_POSE_SOCKET");
  const double preview_fps = std::getenv("RM_PREVIEW_FPS") ? std::stod(std::getenv("RM_PREVIEW_FPS")) : 60;
  if (!std::isfinite(preview_fps) || preview_fps < 10 || preview_fps > 120)
    throw std::runtime_error("RM_PREVIEW_FPS must be between 10 and 120");
  std::ofstream detection_log, timing_log;
  for (auto entry : {std::make_pair("RM_DETECTION_LOG", &detection_log), std::make_pair("RM_TIMING_LOG", &timing_log)}) {
    if (const char* path = std::getenv(entry.first)) {
      entry.second->open(path, std::ios::app);
      if (!*entry.second) throw std::runtime_error("Cannot open runtime log");
      *entry.second << std::setprecision(12);
    }
  }
  devices.open();
  if (config.display) {
    cv::namedWindow("RoboMaster training", cv::WINDOW_AUTOSIZE);
    cv::moveWindow("RoboMaster training", 20, 40);
  }
  std::optional<training::SensorData> current;
  std::vector<Armor> lights;
  std::uint64_t sequence = 0, logged = 0, rounds = 0, commanded = 0;
  unsigned resolution_width = calibration.width, resolution_height = calibration.height;
  auto last_preview = training::TimePoint{};
  auto last_write = training::TimePoint{};
  auto last_flush = training::Clock::now();
  auto last_error = training::TimePoint{};
  // ---- W3 发布路径开关 ----
  // RM_PUBLISH_WAKE=0 回退 round23 行为（主循环先 read() 等下一帧再取 latest()，
  // 且每个输入帧重发当前结果，含 stale shoot=true）；默认 1 = 解算完成即唤醒发布，
  // 只在新结果到达时发布一次。回退开关便于现场 A/B 与快速止损。
  const bool publish_wake = [] {
    const char* value = std::getenv("RM_PUBLISH_WAKE");
    return value == nullptr || std::atoi(value) != 0;
  }();
  // 无新结果超过 50 ms 时的保发方式：hold（默认）= 重发上一帧控制指令但 shoot=false
  // （云台伺服连续、绝不重复 stale 开火）；stop = 直接发零指令（fail-closed）。
  const bool keepalive_hold = [] {
    const char* value = std::getenv("RM_PUBLISH_KEEPALIVE");
    return value == nullptr || std::string(value) != "stop";
  }();
  const char* wait_env = std::getenv("RM_PUBLISH_WAIT_MS");
  const long wait_override = wait_env ? std::strtol(wait_env, nullptr, 10) : 0;
  const auto publish_wait_timeout = std::chrono::milliseconds(
      wait_env && wait_override >= 5 && wait_override <= 500 ? wait_override : 50);
  // W3 A/B 臂：completion-wake + 输入帧保发。
  // 2026-11-27 闭环 A/B 根因（io.jsonl）：completion-wake 每结果只发一次，近静止下
  // 消息间隔 = 处理周期（~28 ms），而仿真器射频冷却 ~100 ms 按收到消息计时，实际
  // 发射间隔被量化成 ceil(100/28)*28 ≈ 112–117 ms（legacy 消息间隔 ~15 ms → ~108 ms），
  // can_fire 比例两臂都是 99%，差异全部来自消息稀疏度 → 射速 -5%、DPS -4.5%。
  // 打开后等待用短 tick（默认 3 ms）轮询结果：既保留"结果完成 ≤3 ms 内发布"，
  // 又能像 legacy 一样在每次读到输入帧时重发最新结果命令（含 shoot，result_age<=150），
  // 把消息间隔恢复到 legacy 的 ~15 ms 级别。
  // RM_PUBLISH_REPUBLISH=0 = 回到"每结果只发一次"的 completion-wake（arm1）。
  const bool publish_republish = [] {
    const char* value = std::getenv("RM_PUBLISH_REPUBLISH");
    return value == nullptr || std::atoi(value) != 0;
  }();
  const char* republish_env = std::getenv("RM_PUBLISH_REPUBLISH_MS");
  const long republish_override = republish_env ? std::strtol(republish_env, nullptr, 10) : 0;
  // tick 实测（桩 60 Hz 相机 + 8 s/臂）：tick=0/1/2/3 ms 下消息间隔都回到 ~10 ms，
  // 而 result_ready->write p50 分别为 7.7/5.4/6.6/8.1 ms → 默认取 1 ms（最接近
  // legacy 的 4.7 ms，同时保留 ~120 次/s 的密集发布）。
  const auto republish_tick = std::chrono::milliseconds(
      republish_env && republish_override >= 1 && republish_override <= 20 ? republish_override : 1);
  // 指令发布频率（Hz）。仿真器射频闸门是"每帧 tick 累积 >= 100 ms 就绪，但只在
  // 收到新消息的那一帧才发射"（ros2/plugin.rs process_subscription + AverageRateLimiter），
  // 因此实际发射间隔 = 100 ms + "闸门就绪后等到下一条消息"的平均时延。旧实现只在
  // 读到输入帧（~60 Hz）时保发，平均等待 ~8 ms → 184 发/20 s（9.14 Hz，损失 8.6%）。
  // 把保发改成与输入帧解耦的定时重发（默认 200 Hz，平均等待 ~2.5 ms）可把射频
  // 量化损失压到 ~3%：near/far 静止 +5~6 DPS，平移/旋转同比例受益。
  // 语义不变：仍然只重发"最新的新鲜结果"（result_age<=150 ms，含程序自己的 shoot
  // 门控），过期后走 50 ms keepalive（shoot=false）。RM_PUBLISH_RATE_HZ=0 回退旧行为。
  const char* publish_rate_env = std::getenv("RM_PUBLISH_RATE_HZ");
  const long publish_rate_override = publish_rate_env ? std::strtol(publish_rate_env, nullptr, 10) : 0;
  // 默认 0 = 关闭定时保发，保持"只在读到输入帧时保发"的旧行为（A/B 实测 200 Hz
  // 定时保发反而 -2.5 DPS：仿真订阅端每帧只消费一条消息，发布率高于消费率会积压
  // 陈旧指令）。保留开关用于探索与消费率匹配的中间频率（如 100/120 Hz）。
  const double publish_rate_hz =
      publish_rate_env && publish_rate_override >= 0 && publish_rate_override <= 1000
          ? static_cast<double>(publish_rate_override)
          : 0.0;
  const auto republish_min_gap = publish_rate_hz > 0
      ? std::chrono::duration_cast<training::Clock::duration>(
            std::chrono::duration<double>(1.0 / publish_rate_hz))
      : training::Clock::duration::zero();
  const auto publish_wait =
      publish_wake && publish_republish ? republish_tick : publish_wait_timeout;
  constexpr auto kKeepalivePeriod = std::chrono::milliseconds(50);
  std::uint64_t consumed = 0;  // 最近一次取到的结果序列号（wake 路径等待基准）
  training::Command held_command{};
  bool held_valid = false;
  std::shared_ptr<const training::ProcessedFrame> last_result;  // 保发用的最新结果
  std::uint64_t publishes = 0, keepalives = 0, republishes = 0;
  std::vector<double> publish_wait_ms, solve_to_publish_ms;
  std::vector<training::TimePoint> write_times;  // 全部 DDS 写时刻（发布节奏诊断）
  double last_publish_wait_ms = -1, last_solve_to_publish_ms = -1;
  // 启动日志：A/B 时先确认实际生效的发布路径与保发策略。
  std::cout << "Publish path: "
            << (publish_wake
                    ? (publish_republish ? "completion-wake + input-frame republish"
                                         : "completion-wake (publish once per result)")
                    : "legacy read-then-latest (input-rate repeats)")
            << " | keepalive=" << (keepalive_hold ? "hold-without-shoot" : "stop") << "@"
            << kKeepalivePeriod.count() << "ms | wait_timeout=" << publish_wait.count()
            << "ms" << std::endl;
  while (!interrupted) {
    const auto input = devices.read();
    if (input) {
      current = *input;
      ++sequence;
      // 现场分辨率与 YAML 不一致时按实际图像更新（只改宽高，内参仍由 YAML 决定）。
      if (current->image.cols != static_cast<int>(resolution_width) ||
          current->image.rows != static_cast<int>(resolution_height)) {
        resolution_width = static_cast<unsigned>(current->image.cols);
        resolution_height = static_cast<unsigned>(current->image.rows);
        processor.set_resolution(resolution_width, resolution_height);
        std::cout << "Image resolution: " << resolution_width << "x" << resolution_height
                  << " (configured "
                  << training::load_calibration(config).width << "x"
                  << training::load_calibration(config).height << ")" << std::endl;
      }
      // 预览灯条检测已移到下面的预览分支内（W3）：它只被预览使用，不应挡在
      // processor.submit 之前抬高"解算完成→发布"的延迟。
      image_dumper.submit(current->ros_stamp_ns, current->image);
      processor.submit(sequence, *current);
    }
    // W3：完成驱动发布。处理器线程算完一帧就 notify，这里立刻取结果并发布，
    // 不再"先 read() 等下一帧图像、再取 latest()"（旧结构额外等 7–11 ms）。
    std::shared_ptr<const training::ProcessedFrame> result;
    if (publish_wake)
      result = processor.wait_latest(consumed, publish_wait);
    else
      result = processor.latest();  // 回退：round23 的非阻塞取法
    const auto now = training::Clock::now();
    const double result_age = result ? std::chrono::duration<double, std::milli>(now-result->input.timestamp).count() : 1e9;
    if (publish_wake && result) consumed = result->sequence;
    if (result) last_result = result;  // 输入帧保发的最新命令来源
    // 先发布、后写日志：检测日志的格式化/写盘不能挡在"解算完成→发布"路径上。
    if (result && result->sequence != commanded && result->error.empty() && result_age <= 150) {
      commanded = result->sequence;
      devices.write(result->command);
      last_write = now;
      write_times.push_back(now);
      held_command = result->command;  // 保发只保留控制量，shoot 一律清零
      held_valid = true;
      ++publishes;
      if (result->completed_at != training::TimePoint{})
        last_publish_wait_ms =
            std::chrono::duration<double, std::milli>(now - result->completed_at).count();
      if (result->processed_at != training::TimePoint{})
        last_solve_to_publish_ms =
            std::chrono::duration<double, std::milli>(now - result->processed_at).count();
      if (publish_wait_ms.size() < 200000) {
        publish_wait_ms.push_back(last_publish_wait_ms);
        solve_to_publish_ms.push_back(last_solve_to_publish_ms);
      }
    } else if (!publish_wake && (input || now-last_write >= kKeepalivePeriod)) {
      // 回退路径（RM_PUBLISH_WAKE=0）：保持 round23 的"每个输入帧重发当前结果"语义，
      // 只用于 A/B 对照；新路径不再发送 stale shoot=true。
      training::Command command{};
      if (input && result && result->error.empty() && result_age <= 150) command = result->command;
      devices.write(command);
      last_write = now;
      write_times.push_back(now);
    } else if (publish_wake && publish_republish &&
               (input || (publish_rate_hz > 0 && now - last_write >= republish_min_gap))) {
      // 输入帧保发（A/B arm2）：复刻 legacy 的"每次读到输入帧就重发最新结果命令"。
      // 结果新鲜（<=150 ms）时带上 shoot，与 legacy 完全一致；过期则发零指令。
      // 这不是额外引入的重复开火——legacy 基线本来就按输入帧率重发，本臂只是把它
      // 找回来，同时保留"结果完成即发布"的低延迟。
      training::Command command{};
      if (last_result && last_result->error.empty() &&
          std::chrono::duration<double, std::milli>(now - last_result->input.timestamp).count() <= 150)
        command = last_result->command;
      devices.write(command);
      last_write = now;
      ++republishes;
      write_times.push_back(now);
    } else if (publish_wake && now-last_write >= kKeepalivePeriod) {
      // 无新结果超过 50 ms 才保发：默认重发上一帧控制指令但 shoot=false（云台伺服
      // 连续、不重复开火）；RM_PUBLISH_KEEPALIVE=stop 时发零指令 fail-closed。
      training::Command command{};
      if (keepalive_hold && held_valid) {
        command = held_command;
        command.shoot = false;
      }
      devices.write(command);
      last_write = now;
      write_times.push_back(now);
      ++keepalives;
    }
    if (result && result->sequence != logged) {
      logged = result->sequence;
      log_detection(detection_log, *result);
      if (!result->error.empty() && now-last_error >= std::chrono::seconds(2)) {
        std::cerr << "Detector unavailable: " << result->error << std::endl;
        last_error = now;
      }
    }
    if (interrupted) break;
    if (++rounds % 500 == 0)
      std::cout << "IO frames=" << sequence << " processed=" << (result ? result->sequence : 0)
                << " overwritten=" << processor.overwritten() << " publishes=" << publishes
                << " republishes=" << republishes << " keepalives=" << keepalives
                << " allow_fire=" << config.allow_fire << std::endl;
    if (config.display) {
      if (current && now-last_preview >= std::chrono::duration<double>(1/preview_fps)) {
        const double camera_age = std::chrono::duration<double, std::milli>(now-current->timestamp).count();
        std::vector<Armor> armors;
        if (camera_age <= 200) {
          // W3：预览灯条检测从"submit 之前的控制路径"移进预览分支，只在预览 tick
          // 对同一张 current 图像跑一次；输入图像与检测函数不变，显示语义一致。
          // 预览复用（RM_PREVIEW_REUSE=0 可回退）：若控制线程已经处理完这一帧，
          // 直接复用它的检测结果，避免主线程再做一次全帧灯条检测（省 2–4 ms/预览 tick
          // 的 CPU，降低与控制线程的争用；显示内容逐位一致）。
          static const bool preview_reuse = [] {
            const char* value = std::getenv("RM_PREVIEW_REUSE");
            return value == nullptr || std::string(value) != "0";
          }();
          if (backend == "hybrid" || backend == "opencv") {
            if (preview_reuse && result && result->error.empty() && result->sequence == sequence)
              lights = result->armors;
            else
              lights = training::lesson03_lightbars(current->image);
          }
          if (backend == "opencv") armors = lights;
          else if (result && result->error.empty() && result_age <= 200) {
            if (backend == "hybrid") {
              const auto aligned = result->sequence == sequence ? result->armors : align_pose(*result, current->image);
              armors = verified_current_lights(current->image, lights, aligned);
            }
            else if (result->sequence == sequence) armors = result->armors;
            else if (result_age <= 150) armors = align_pose(*result, current->image);
          }
        }
        cv::Mat preview;
        const double scale = std::min(1.0, 1280.0/current->image.cols);
        cv::resize(current->image, preview, {}, scale, scale, cv::INTER_AREA);
        for (const auto& armor : armors) {
          for (int i = 0; i < 4; ++i)
            cv::line(preview, armor.corners[i]*scale, armor.corners[(i+1)%4]*scale, {0,255,0}, 2);
          const auto anchor = armor.corners[0]*scale;
          const cv::Point origin(std::clamp(cvRound(anchor.x),4,std::max(4,preview.cols-145)),std::max(22,cvRound(anchor.y)-12));
          cv::rectangle(preview, {origin.x-3,origin.y-22,146,29}, {24,24,24}, cv::FILLED);
          cv::putText(preview,class_name(armor.class_id)+cv::format("  %.2f",armor.confidence),origin,
                      cv::FONT_HERSHEY_SIMPLEX,.65,{0,255,0},2,cv::LINE_AA);
        }
        cv::rectangle(preview,{14,14,490,245},{25,25,25},cv::FILLED);
        text_line(preview,"ARMOR | "+std::string(backend=="hybrid"?"CV + POSE":backend)+(cuda?" CUDA":" CPU"),43,{0,255,0});
        text_line(preview,cv::format("Objects: %zu    Image: %d x %d",armors.size(),current->image.cols,current->image.rows),73);
        if (!armors.empty()) {
          const auto& selected=*std::max_element(armors.begin(),armors.end(),[](const auto& a,const auto& b){return a.confidence<b.confidence;});
          const auto center=(selected.corners[0]+selected.corners[1]+selected.corners[2]+selected.corners[3])*.25f;
          const double width=(cv::norm(selected.corners[1]-selected.corners[0])+cv::norm(selected.corners[2]-selected.corners[3]))*.5;
          const double height=(cv::norm(selected.corners[3]-selected.corners[0])+cv::norm(selected.corners[2]-selected.corners[1]))*.5;
          const std::string color=selected.class_id<0?"UNKNOWN":selected.class_id<7?"BLUE":"RED";
          text_line(preview,"ID: "+class_name(selected.class_id)+"  Color: "+color+"  "+(selected.large_armor?"LARGE":"SMALL")+" (est.)",103);
          text_line(preview,cv::format("%s: %.2f",model_score?"Model confidence":"Geometry score",selected.confidence),133);
          text_line(preview,cv::format("Center: (%.0f, %.0f) px",center.x,center.y),163);
          text_line(preview,cv::format("Lamp span: %.0f x %.0f px",width,height),193);
        } else text_line(preview, result && !result->error.empty()?"Classifier unavailable":"No verified armor / waiting",113,{0,200,255});
        text_line(preview,cv::format("Camera age: %.0f ms  Result: %.0f ms",camera_age,result?result_age:0),223,
                  camera_age>200?cv::Scalar(0,100,255):cv::Scalar(190,190,190));
        if (result && result_age<=150 && result->tracking.observed) {
          const auto& track=result->tracking;
          if (track.target) {
            const auto& p=track.target->position;const auto& v=track.target->velocity;
            cv::rectangle(preview,{14,preview.rows-95,1000,85},{25,25,25},cv::FILLED);
            text_line(preview,cv::format("%s  position m: [%.3f %.3f %.3f]  speed: %.3f m/s",
                training::track_phase_name(track.phase),p.x(),p.y(),p.z(),v.norm()),preview.rows-66,{0,255,0});
            text_line(preview,cv::format("n=%.0f ms | approximate lightbar model | GT evaluation: lesson04_demo",
                track.parameters.prediction_horizon_ms),preview.rows-36,{255,160,100});
          }
          if (result->sequence==sequence) {
            const auto projected=training::project_prediction(track,calibration,track.parameters.prediction_horizon_ms);
            if (projected.size()==4)for(int k=0;k<4;++k)
              cv::line(preview,projected[k]*scale,projected[(k+1)%4]*scale,{255,100,30},2,cv::LINE_AA);
          }
        }
        cv::imshow("RoboMaster training",preview);
        if (timing_log.is_open()) {
          const double timestamp=std::chrono::duration<double>(training::Clock::now().time_since_epoch()).count();
          timing_log<<"{\"t\":"<<timestamp<<",\"frame\":"<<sequence<<",\"capture_age_ms\":"<<camera_age
                    <<",\"result_age_ms\":"<<(result?result_age:-1)<<",\"processing_ms\":"<<(result?result->processing_ms:0)
                    <<",\"publish_wait_ms\":"<<last_publish_wait_ms
                    <<",\"solve_to_publish_ms\":"<<last_solve_to_publish_ms
                    <<",\"objects\":"<<armors.size()<<",\"overwritten\":"<<processor.overwritten()<<"}\n";
        }
        last_preview=now;
      }
      const int key=cv::waitKey(1);
      if (key==27 || key=='q') break;
    }
    if (now-last_flush>=std::chrono::seconds(1)) {
      detection_log.flush();timing_log.flush();last_flush=now;
    }
  }
  devices.write(training::Command{});
  processor.stop();
  devices.close();
  // W3 验收指标：解算完成→DDS 发布的延迟分布。基线（RM_PUBLISH_WAKE=0）用同一份
  // 统计可直接对比；点位为 result_ready→write（主循环等待）与 solve_done→write。
  if (!publish_wait_ms.empty()) {
    auto percentile = [](std::vector<double> values, double q) {
      const std::size_t index =
          std::min(values.size() - 1, static_cast<std::size_t>(q * (values.size() - 1)));
      std::nth_element(values.begin(), values.begin() + index, values.end());
      return values[index];
    };
    std::vector<double> write_gaps;
    for (std::size_t i = 1; i < write_times.size(); ++i)
      write_gaps.push_back(
          std::chrono::duration<double, std::milli>(write_times[i] - write_times[i - 1]).count());
    std::cout << "Publish latency ("
              << (publish_wake ? (publish_republish ? "wake+republish" : "wake") : "legacy")
              << "): n=" << publish_wait_ms.size() << " result_ready->write p50="
              << percentile(publish_wait_ms, 0.50) << " p90=" << percentile(publish_wait_ms, 0.90)
              << " p99=" << percentile(publish_wait_ms, 0.99)
              << " max=" << percentile(publish_wait_ms, 1.0)
              << " ms | solve_done->write p50=" << percentile(solve_to_publish_ms, 0.50)
              << " p90=" << percentile(solve_to_publish_ms, 0.90)
              << " ms | writes=" << write_times.size() << " write_gap p50="
              << percentile(write_gaps, 0.50) << " p90=" << percentile(write_gaps, 0.90)
              << " ms | publishes=" << publishes << " republishes=" << republishes
              << " keepalives=" << keepalives << std::endl;
  } else {
    std::cout << "Publish latency: no result published in this run (publishes=0)" << std::endl;
  }
  if (config.display) cv::destroyAllWindows();
}
