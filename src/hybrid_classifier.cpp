#include "hybrid_classifier.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace training {
namespace {

using SteadyClock = std::chrono::steady_clock;

// 旧 detect_hybrid 的两个 TTL，语义保持不变。
constexpr auto kVerifiedTtl = std::chrono::milliseconds(2000);
constexpr auto kRejectedTtl = std::chrono::milliseconds(300);
// 缓存条目上限：正常场景每帧 <=4 个候选、TTL 2 s，条目数很少；上限只防御
// "跟踪匹配连续失败"时每帧新增条目的极端退化，避免无界增长。
constexpr std::size_t kMaxCacheEntries = 128;

double steady_seconds() {
  return std::chrono::duration<double>(SteadyClock::now().time_since_epoch()).count();
}

std::string json_escape(const char* text) {
  std::string out;
  for (const char* cursor = text; cursor && *cursor; ++cursor) {
    switch (*cursor) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default: out += *cursor; break;
    }
  }
  return out;
}

// ---------------- 几何工具（与旧 detect_hybrid 逐行一致） ----------------

bool plausible_plate_size(const cv::Rect& plate, const cv::Rect& predicted) {
  if (plate.width <= 0 || plate.height <= 0) return false;
  const double width_ratio = static_cast<double>(predicted.width) / plate.width;
  const double height_ratio = static_cast<double>(predicted.height) / plate.height;
  return width_ratio >= 0.70 && width_ratio <= 1.35 && height_ratio >= 0.60 && height_ratio <= 1.80;
}

double rect_overlap(const cv::Rect& a, const cv::Rect& b) {
  const double intersection = (a & b).area();
  const double united = a.area() + b.area() - intersection;
  return united > 0 ? intersection / united : 0.0;
}

// 缓存复用时的"同板"判据：两帧间板移动小于约一个板宽即视为同一块（Bbox IoU 在
// 运动/旋转下太严）。保持不变。
bool same_hybrid_track(const cv::Rect& cached, const cv::Rect& plate) {
  if (plate.width <= 0 || plate.height <= 0 || cached.width <= 0 || cached.height <= 0)
    return false;
  const double width_ratio = static_cast<double>(cached.width) / plate.width;
  const double height_ratio = static_cast<double>(cached.height) / plate.height;
  if (width_ratio < 0.70 || width_ratio > 1.40 || height_ratio < 0.60 || height_ratio > 1.80)
    return false;
  const double dx = (cached.x + cached.width * 0.5) - (plate.x + plate.width * 0.5);
  const double dy = (cached.y + cached.height * 0.5) - (plate.y + plate.height * 0.5);
  return std::abs(dx) <= 0.9 * plate.width && std::abs(dy) <= 1.5 * plate.height;
}

// ---------------- 控制路径 / worker 之间的数据 ----------------

struct CacheEntry {
  cv::Rect plate;
  bool blue = false;
  int class_id = -1;  // -1 = 最近一次尝试未确认数字（rejected TTL）
  double confidence = 0;
  SteadyClock::time_point classified_at{};
};

// 控制路径准备好的一个候选：几何 + 实测灯条颜色。后台 worker 只依赖这些和原图，
// 不再回读检测层状态，保证线程边界清晰。
struct Candidate {
  cv::Rect plate;
  cv::Point2f anchor;  // 证据日志的 plate 字段（旧实现记录 corners[0]）
  cv::Point2f center;
  double lamp_span = 0;
  double blue_minus_red = 0;
  bool color_known = false;
  bool blue = false;
};

// 一次"候选 -> 网络编号"分类的结果（旧 HybridObservation 的 NN 部分）。
struct CandidateClass {
  int class_id = -1;
  double confidence = 0;
  double margin = 0;
  double confirmed_scale = 0;
  int crops = 0;
  int predictions = 0;
  int overlapping = 0;
  int size_rejected = 0;
  bool attempted = false;
  bool confirmed = false;
  const char* outcome = "color_unknown";
};

// 证据日志里的一条候选记录。
struct LogRecord {
  CandidateClass cls;
  int class_id = -1;   // -1 = 未确认（可能与 cls.class_id 不同：低置信但最优类）
  double confidence = 0;
  const char* source = "none";  // cache / cache_rejected / nn / none
};

// 控制线程准备候选（纯图像计算，不碰共享状态）：灯条颜色用小区域两条线取均值，
// 而不是整帧 mask（旧实现注释：整帧 mask 分配+扫描 1440x1080 会主导缓存帧成本）。
Candidate make_candidate(const cv::Mat& image, const Armor& armor) {
  Candidate candidate;
  const std::vector<cv::Point2f> points(armor.corners.begin(), armor.corners.end());
  candidate.plate = cv::boundingRect(points);
  candidate.anchor = armor.corners[0];
  candidate.center = (armor.corners[0] + armor.corners[1] + armor.corners[2] + armor.corners[3]) *
                     0.25f;
  candidate.lamp_span = (cv::norm(armor.corners[1] - armor.corners[0]) +
                         cv::norm(armor.corners[2] - armor.corners[3])) *
                        0.5;
  const int thickness = std::max(2, cvRound(candidate.plate.height * 0.15));
  const int padding = thickness + 1;
  const cv::Rect lamp_region =
      (candidate.plate + cv::Size(2 * padding, 2 * padding) - cv::Point(padding, padding)) &
      cv::Rect(0, 0, image.cols, image.rows);
  if (!lamp_region.empty()) {
    const cv::Point2f lamp_origin(lamp_region.x, lamp_region.y);
    cv::Mat lamp_mask = cv::Mat::zeros(lamp_region.size(), CV_8UC1);
    cv::line(lamp_mask, armor.corners[0] - lamp_origin, armor.corners[3] - lamp_origin,
             cv::Scalar(255), thickness);
    cv::line(lamp_mask, armor.corners[1] - lamp_origin, armor.corners[2] - lamp_origin,
             cv::Scalar(255), thickness);
    const cv::Scalar lamp_color = cv::mean(image(lamp_region), lamp_mask);
    candidate.blue_minus_red = static_cast<double>(lamp_color[0] - lamp_color[2]);
  }
  // 队伍颜色独立实测：网络只投"数字"，实测颜色决定蓝/红。实测 |B-R| < 25 视为颜色未知。
  candidate.color_known = std::abs(candidate.blue_minus_red) >= 25.0;
  candidate.blue = candidate.blue_minus_red > 0;
  return candidate;
}

// 单候选分类：多尺度 context + detect_pose + 颜色融合 + 几何防误检 + 置信/margin 门限。
// 逻辑逐行搬自旧 detect_hybrid 的 proposal 内循环；budget 按引用扣减（每帧全局预算），
// preferred_scale 是旧实现"成功尺度优先复用"的提示值。
CandidateClass classify_candidate(const cv::Mat& image, const Candidate& candidate,
                                  const HybridOptions& options, int& budget,
                                  double preferred_scale) {
  CandidateClass result;
  if (!candidate.color_known) {
    result.outcome = "color_unknown";
    return result;
  }
  if (!options.pose) {
    result.outcome = "pose_unavailable";
    return result;
  }
  std::vector<double> contexts;
  if (preferred_scale > 0) contexts.push_back(preferred_scale);
  for (double scale : options.crop_scales) {
    if (std::find(contexts.begin(), contexts.end(), scale) == contexts.end())
      contexts.push_back(scale);
  }
  int best_class = -1;
  double best_score = 0.0;
  double alternative_score = 0.0;
  for (double context : contexts) {
    if (budget <= 0) break;
    const int width = std::max(96, cvRound(candidate.lamp_span * context));
    const int height = cvRound(width * 0.75);
    const cv::Rect region = cv::Rect(cvRound(candidate.center.x) - width / 2,
                                     cvRound(candidate.center.y) - height / 2, width, height) &
                            cv::Rect(0, 0, image.cols, image.rows);
    if (region.width < 32 || region.height < 32) continue;
    --budget;
    ++result.crops;
    std::array<double, 14> class_scores{};
    const cv::Mat crop = image(region);
    const cv::Mat pose_image = options.prepare_crop ? options.prepare_crop(crop) : crop;
    const std::vector<Armor> predictions = options.pose(pose_image);
    for (const auto& prediction : predictions) {
      ++result.predictions;
      if (prediction.class_id < 0 || prediction.class_id >= 14) continue;
      std::vector<cv::Point2f> predicted_points;
      for (auto point : prediction.corners)
        predicted_points.push_back(point + cv::Point2f(region.x, region.y));
      const cv::Rect predicted_plate = cv::boundingRect(predicted_points);
      const double overlap = rect_overlap(candidate.plate, predicted_plate);
      if (overlap < 0.5) continue;
      if (!plausible_plate_size(candidate.plate, predicted_plate)) {
        ++result.size_rejected;
        continue;
      }
      ++result.overlapping;
      // 数字编号在蓝/红对里共用；把实测颜色折进类别。
      const int digit = prediction.class_id < 7 ? prediction.class_id : prediction.class_id - 7;
      const int fused_class = digit + (candidate.blue ? 0 : 7);
      class_scores[fused_class] =
          std::max(class_scores[fused_class], static_cast<double>(prediction.confidence));
    }
    best_class = -1;
    best_score = alternative_score = 0.0;
    for (int id = 0; id < 14; ++id) {
      if (class_scores[id] > best_score) {
        alternative_score = best_score;
        best_score = class_scores[id];
        best_class = id;
      } else {
        alternative_score = std::max(alternative_score, class_scores[id]);
      }
    }
    if (best_score >= options.min_confidence &&
        best_score - alternative_score >= options.min_margin) {
      result.confirmed_scale = context;
      break;
    }
  }
  result.class_id = best_class;
  result.confidence = best_score;
  result.margin = best_score - alternative_score;
  result.attempted = result.crops > 0;
  result.confirmed = candidate.color_known && best_class >= 0 &&
                     best_score >= options.min_confidence &&
                     best_score - alternative_score >= options.min_margin;
  if (result.confirmed) {
    result.outcome = "verified";
  } else if (!result.crops) {
    result.outcome = "no_valid_crop";
  } else if (!result.predictions) {
    result.outcome = "no_pose_candidate";
  } else if (!result.overlapping) {
    result.outcome = "insufficient_overlap";
  } else if (best_class < 0 || best_score < options.min_confidence) {
    result.outcome = "low_confidence";
  } else {
    result.outcome = "ambiguous_class";
  }
  return result;
}

void append_log_record(std::ostringstream& out, const Candidate& candidate,
                       const LogRecord& record) {
  out << "{\"plate\":[" << candidate.anchor.x << ',' << candidate.anchor.y << ']'
      << ",\"blue_minus_red\":" << candidate.blue_minus_red << ",\"outcome\":\""
      << record.cls.outcome << '\"' << ",\"crops\":" << record.cls.crops
      << ",\"predictions\":" << record.cls.predictions
      << ",\"overlapping\":" << record.cls.overlapping
      << ",\"size_rejected\":" << record.cls.size_rejected
      << ",\"class_id\":" << record.class_id << ",\"confidence\":" << record.confidence
      << ",\"margin\":" << record.cls.margin << ",\"scale\":" << record.cls.confirmed_scale
      << ",\"source\":\"" << record.source << "\"}";
}

std::string build_log_line(const char* phase, std::uint64_t frame, bool async,
                           const std::vector<Candidate>& candidates,
                           const std::vector<LogRecord>& records, double lag_ms = -1.0,
                           double worker_ms = -1.0) {
  std::ostringstream out;
  out << std::setprecision(10);
  out << "{\"t\":" << steady_seconds() << ",\"frame\":" << frame << ",\"phase\":\""
      << phase << "\",\"async\":" << (async ? 1 : 0);
  if (lag_ms >= 0) out << ",\"lag_ms\":" << lag_ms;
  if (worker_ms >= 0) out << ",\"worker_ms\":" << worker_ms;
  out << ",\"proposals\":[";
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    if (i) out << ',';
    append_log_record(out, candidates[i], records[i]);
  }
  out << "]}";
  return out.str();
}

// ---------------- 异步分类器（进程级单例） ----------------

class HybridClassifier {
 public:
  HybridClassifier() = default;
  ~HybridClassifier() { shutdown(); }
  HybridClassifier(const HybridClassifier&) = delete;
  HybridClassifier& operator=(const HybridClassifier&) = delete;

  std::vector<Armor> detect(const cv::Mat& image, const HybridOptions& options);
  void shutdown();
  HybridStats stats() const;

 private:
  struct Job {
    cv::Mat image;  // 只读像素引用（cv::Mat 共享引用计数；控制线程不再写这张图）
    std::uint64_t frame = 0;
    SteadyClock::time_point submitted_at{};
    HybridOptions options;
    std::vector<Candidate> candidates;
  };

  void run();
  void process(const Job& job);
  void start_worker_locked();
  void prune_locked(SteadyClock::time_point now);
  CacheEntry* find_locked(bool blue, const cv::Rect& plate);
  void remember_locked(const Candidate& candidate, const CandidateClass& cls);
  void write_log_locked(const std::string& line);

  mutable std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<Job> pending_;
  std::vector<CacheEntry> cache_;
  std::thread worker_;
  bool stopping_ = false;   // 受 mutex_ 保护
  bool started_ = false;    // 受 mutex_ 保护
  std::atomic<bool> stop_flag_{false};  // worker 在候选之间快速中止（长任务关停用）
  std::uint64_t frame_counter_ = 0;     // 受 mutex_ 保护
  HybridStats frame_;                   // 最近一帧统计（受 mutex_ 保护）
  std::uint64_t worker_done_ = 0;       // 受 mutex_ 保护
  std::uint64_t worker_verified_ = 0;
  std::uint64_t worker_dropped_ = 0;
  std::uint64_t worker_errors_ = 0;
  double last_nn_ms_ = 0;
  // 旧实现的 static preferred_scale：只在分类线程读写；用原子量防御 async/sync 模式
  // 在运行中切换的极端情况（正常情况下同一进程只会走其中一条路径）。
  std::atomic<double> preferred_scale_{0.0};
  std::ofstream hybrid_log_;
  bool hybrid_log_attempted_ = false;
};

HybridClassifier& classifier_instance() {
  static HybridClassifier classifier;
  return classifier;
}

std::vector<Armor> HybridClassifier::detect(const cv::Mat& image, const HybridOptions& options) {
  if (image.empty() || image.type() != CV_8UC3) return {};
  if (!options.lightbars)
    throw std::runtime_error("hybrid detection requires a lightbar detector");

  // 1) 控制路径：opencv 几何检测（与旧 detect_hybrid 调用的同一函数）。
  std::vector<Armor> output = options.lightbars(image);
  std::vector<Candidate> candidates;
  candidates.reserve(output.size());
  for (const auto& armor : output) candidates.push_back(make_candidate(image, armor));

  std::vector<LogRecord> records(candidates.size());
  std::vector<std::size_t> misses;
  const auto now = SteadyClock::now();
  std::uint64_t frame = 0;
  bool submitted = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    frame = ++frame_counter_;
    if (options.reuse_classification)
      prune_locked(now);
    else
      cache_.clear();
    frame_ = HybridStats{};
    frame_.enabled = true;
    frame_.async = options.async;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      const Candidate& candidate = candidates[i];
      LogRecord& record = records[i];
      if (options.reuse_classification) {
        if (CacheEntry* cached = find_locked(candidate.blue, candidate.plate)) {
          cached->plate = candidate.plate;  // 命中后板随目标滑动（旧行为）
          if (cached->class_id >= 0) {
            record.class_id = cached->class_id;
            record.confidence = cached->confidence;
            record.cls.outcome = "cached";
            record.source = "cache";
            output[i].class_id = cached->class_id;
            output[i].confidence = cached->confidence;
            ++frame_.cache_verified;
          } else {
            record.cls.outcome = "cached_rejected";
            record.source = "cache_rejected";
            ++frame_.cache_rejected;
          }
          continue;
        }
      }
      if (!candidate.color_known) {
        record.cls.outcome = "color_unknown";
        ++frame_.skipped;
        continue;
      }
      if (!options.pose) {
        record.cls.outcome = "pose_unavailable";
        ++frame_.skipped;
        continue;
      }
      record.cls.outcome = options.async ? "pending_async" : "pending_sync";
      misses.push_back(i);
    }
    if (options.async) {
      if (!misses.empty() && !stopping_) {
        start_worker_locked();
        Job job;
        job.image = image;
        job.frame = frame;
        job.submitted_at = now;
        job.options = options;
        job.candidates.reserve(misses.size());
        for (std::size_t index : misses) job.candidates.push_back(candidates[index]);
        if (pending_) ++worker_dropped_;  // 旧任务还没跑就被更新帧覆盖
        pending_ = std::move(job);
        frame_.submitted = static_cast<int>(misses.size());
        submitted = true;
      } else if (!misses.empty()) {
        // 已经 shutdown：保持 opencv 几何，不再投递（优雅降级）。
        for (std::size_t index : misses) {
          records[index].cls.outcome = "async_stopped";
          ++frame_.skipped;
        }
      }
    }
  }

  if (options.async) {
    if (submitted) ready_.notify_one();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      write_log_locked(build_log_line("control", frame, true, candidates, records));
    }
    return output;
  }

  // 2) 同步回退路径（RM_HYBRID_ASYNC=0）：未命中缓存就在控制线程立即推理，
  //    与改动前的 detect_hybrid 行为一致（含异常向上抛出的语义）。
  int budget = options.inference_budget;
  double preferred = preferred_scale_.load();
  for (std::size_t i : misses) {
    CandidateClass cls = classify_candidate(image, candidates[i], options, budget, preferred);
    if (cls.confirmed) preferred = cls.confirmed_scale;
    LogRecord& record = records[i];
    record.cls = cls;
    record.class_id = cls.class_id;
    record.confidence = cls.confidence;
    record.source = cls.attempted ? "nn" : "none";
    if (cls.confirmed) {
      output[i].class_id = cls.class_id;
      output[i].confidence = cls.confidence;
    }
  }
  preferred_scale_.store(preferred);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (options.reuse_classification) {
      for (std::size_t i : misses) {
        const LogRecord& record = records[i];
        if (record.cls.confirmed || record.cls.attempted) remember_locked(candidates[i], record.cls);
      }
    }
    write_log_locked(build_log_line("sync", frame, false, candidates, records));
  }
  return output;
}

void HybridClassifier::start_worker_locked() {
  if (started_) return;
  stop_flag_.store(false);
  worker_ = std::thread(&HybridClassifier::run, this);
  started_ = true;
}

void HybridClassifier::run() {
  while (true) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      ready_.wait(lock, [&] { return stopping_ || pending_.has_value(); });
      if (stopping_) return;
      job = std::move(*pending_);
      pending_.reset();
    }
    try {
      process(job);
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++worker_errors_;
      // socket/服务端不可用时只降级：保留 opencv 几何、class=-1，不崩溃、不影响控制。
      // 错误日志进 RM_HYBRID_LOG（若有），stderr 限频，避免每帧刷屏。
      write_log_locked("{\"t\":" + std::to_string(steady_seconds()) +
                       ",\"phase\":\"error\",\"frame\":" + std::to_string(job.frame) +
                       ",\"error\":\"" + json_escape(error.what()) + "\"}");
      if (worker_errors_ == 1 || worker_errors_ % 200 == 0)
        std::cerr << "hybrid async classifier: " << error.what() << std::endl;
    } catch (...) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++worker_errors_;
      if (worker_errors_ == 1 || worker_errors_ % 200 == 0)
        std::cerr << "hybrid async classifier: unknown inference error" << std::endl;
    }
  }
}

void HybridClassifier::process(const Job& job) {
  const auto started = SteadyClock::now();
  std::vector<CandidateClass> classes(job.candidates.size());
  std::vector<LogRecord> records(job.candidates.size());
  int budget = job.options.inference_budget;
  double preferred = preferred_scale_.load();
  for (std::size_t i = 0; i < job.candidates.size(); ++i) {
    LogRecord& record = records[i];
    record.cls.outcome = "no_budget";  // 预算耗尽/关停而跳过的候选
    if (stop_flag_.load(std::memory_order_relaxed)) break;
    if (budget <= 0) break;
    // 队列里可能已有"更新帧"被 worker 处理完并写好缓存（单 pending 槽最近帧优先）；
    // 若本任务要分类的候选已有新鲜缓存，直接跳过，避免重复推理/重复写缓存。
    bool cached = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      prune_locked(SteadyClock::now());
      if (CacheEntry* entry = find_locked(job.candidates[i].blue, job.candidates[i].plate)) {
        record.cls.outcome = "cached";
        record.source = "cache";
        if (entry->class_id >= 0) {
          record.class_id = entry->class_id;
          record.confidence = entry->confidence;
        }
        cached = true;
      }
    }
    if (cached) continue;
    classes[i] = classify_candidate(job.image, job.candidates[i], job.options, budget, preferred);
    if (classes[i].confirmed) preferred = classes[i].confirmed_scale;
    record.cls = classes[i];
    record.class_id = classes[i].class_id;
    record.confidence = classes[i].confidence;
    record.source = classes[i].crops > 0 ? "nn" : "none";
  }
  preferred_scale_.store(preferred);
  const double worker_ms =
      std::chrono::duration<double, std::milli>(SteadyClock::now() - started).count();
  const double lag_ms =
      std::chrono::duration<double, std::milli>(started - job.submitted_at).count();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (job.options.reuse_classification) {
      const auto finished = SteadyClock::now();
      prune_locked(finished);
      for (std::size_t i = 0; i < job.candidates.size(); ++i) {
        const CandidateClass& cls = classes[i];
        if (!cls.confirmed && !cls.attempted) continue;
        remember_locked(job.candidates[i], cls);
        if (cls.confirmed) ++worker_verified_;
      }
    }
    ++worker_done_;
    last_nn_ms_ = worker_ms;
    write_log_locked(build_log_line("worker", job.frame, true, job.candidates, records, lag_ms,
                                    worker_ms));
  }
}

void HybridClassifier::prune_locked(SteadyClock::time_point now) {
  cache_.erase(std::remove_if(cache_.begin(), cache_.end(),
                              [&](const CacheEntry& entry) {
                                const auto ttl =
                                    entry.class_id >= 0 ? kVerifiedTtl : kRejectedTtl;
                                return now - entry.classified_at >= ttl;
                              }),
               cache_.end());
}

CacheEntry* HybridClassifier::find_locked(bool blue, const cv::Rect& plate) {
  auto found = std::find_if(cache_.begin(), cache_.end(), [&](const CacheEntry& entry) {
    return entry.blue == blue && same_hybrid_track(entry.plate, plate);
  });
  return found == cache_.end() ? nullptr : &*found;
}

void HybridClassifier::remember_locked(const Candidate& candidate, const CandidateClass& cls) {
  CacheEntry entry;
  entry.plate = candidate.plate;
  entry.blue = candidate.blue;
  entry.class_id = cls.confirmed ? cls.class_id : -1;
  entry.confidence = cls.confirmed ? cls.confidence : 0.0;
  entry.classified_at = SteadyClock::now();
  if (CacheEntry* existing = find_locked(entry.blue, entry.plate)) {
    *existing = entry;  // 同一块板的旧 verified/rejected 记录被最新结果替换
    return;
  }
  if (cache_.size() >= kMaxCacheEntries) cache_.erase(cache_.begin());
  cache_.push_back(entry);
}

void HybridClassifier::write_log_locked(const std::string& line) {
  if (!hybrid_log_attempted_) {
    hybrid_log_attempted_ = true;
    if (const char* path = std::getenv("RM_HYBRID_LOG"); path && *path) {
      hybrid_log_.open(path, std::ios::app);
      hybrid_log_ << std::setprecision(12);
    }
  }
  if (hybrid_log_.is_open()) hybrid_log_ << line << '\n';
}

HybridStats HybridClassifier::stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  HybridStats snapshot = frame_;
  snapshot.worker_done = worker_done_;
  snapshot.worker_verified = worker_verified_;
  snapshot.worker_dropped = worker_dropped_;
  snapshot.worker_errors = worker_errors_;
  snapshot.last_nn_ms = last_nn_ms_;
  return snapshot;
}

void HybridClassifier::shutdown() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
    stop_flag_.store(true);
    pending_.reset();
  }
  ready_.notify_all();
  bool joinable = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    joinable = worker_.joinable();
  }
  if (joinable) worker_.join();
  std::lock_guard<std::mutex> lock(mutex_);
  if (hybrid_log_.is_open()) hybrid_log_.flush();
}

}  // namespace

HybridStats hybrid_classifier_stats() { return classifier_instance().stats(); }

void hybrid_classifier_shutdown() { classifier_instance().shutdown(); }

cv::Mat hybrid_prepare_crop(const cv::Mat& crop) {
  // 可选低光预处理：保持 opt-in。CLAHE 会放大背景灯，默认路径必须与课程基线逐位一致。
  const char* enabled = std::getenv("RM_HYBRID_CLAHE");
  if (!enabled || std::string(enabled) == "0" || crop.empty()) return crop;
  cv::Mat lab;
  cv::cvtColor(crop, lab, cv::COLOR_BGR2Lab);
  std::vector<cv::Mat> planes;
  cv::split(lab, planes);
  const double clip = std::getenv("RM_HYBRID_CLAHE_CLIP")
                          ? std::max(1.0, std::stod(std::getenv("RM_HYBRID_CLAHE_CLIP")))
                          : 2.0;
  auto clahe = cv::createCLAHE(clip, cv::Size(8, 8));
  clahe->apply(planes[0], planes[0]);
  cv::merge(planes, lab);
  cv::Mat out;
  cv::cvtColor(lab, out, cv::COLOR_Lab2BGR);
  return out;
}

std::vector<Armor> hybrid_detection(const cv::Mat& image, const HybridOptions& options) {
  return classifier_instance().detect(image, options);
}

}  // namespace training
