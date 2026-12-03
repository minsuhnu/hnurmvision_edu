#include "nn_proposal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include "pose_inference.hpp"

namespace training {
namespace {

std::vector<Armor> decode_outputs(const std::vector<cv::Mat>& outputs, int input_size, float scale,
                                  int pad_x, int pad_y, int origin_x, int origin_y,
                                  float score_threshold) {
  std::vector<Armor> candidates;
  std::vector<cv::Rect> boxes;
  std::vector<float> scores;
  for (const auto& output : outputs) {
    if (output.dims != 4 || output.size[0] != 1 || output.size[1] != 26 ||
        output.size[2] != output.size[3])
      throw std::runtime_error("pose 输出格式错误：需要 1x26xSxS 三尺度输出");
    const int side = output.size[2];
    const float stride = static_cast<float>(input_size) / side;
    for (int y = 0; y < side; ++y) {
      for (int x = 0; x < side; ++x) {
        const int offset = y * side + x;
        int class_id = 0;
        float confidence = 0.0f;
        for (int c = 0; c < 14; ++c) {
          const float probability = output.ptr<float>(0, 4 + c)[offset];
          if (probability > confidence) {
            confidence = probability;
            class_id = c;
          }
        }
        if (confidence < score_threshold) continue;
        auto value = [&](int channel) { return output.ptr<float>(0, channel)[offset]; };
        const float x1 = ((x + 0.5f - value(0)) * stride - pad_x) / scale + origin_x;
        const float y1 = ((y + 0.5f - value(1)) * stride - pad_y) / scale + origin_y;
        const float x2 = ((x + 0.5f + value(2)) * stride - pad_x) / scale + origin_x;
        const float y2 = ((y + 0.5f + value(3)) * stride - pad_y) / scale + origin_y;
        if (!std::isfinite(x1 + y1 + x2 + y2) || x2 <= x1 || y2 <= y1) continue;
        Armor armor;
        armor.class_id = class_id;
        armor.confidence = confidence;
        // 标签顺序 左上/左下/右下/右上 → 培训接口 左上/右上/右下/左下。
        constexpr int point_order[4] = {0, 3, 2, 1};
        bool valid = true;
        for (int k = 0; k < 4; ++k) {
          const int point = point_order[k];
          const float px = ((value(18 + point * 2) + x + 0.5f) * stride - pad_x) / scale + origin_x;
          const float py = ((value(19 + point * 2) + y + 0.5f) * stride - pad_y) / scale + origin_y;
          valid = valid && std::isfinite(px) && std::isfinite(py);
          armor.corners[k] = {px, py};
        }
        if (!valid) continue;
        const double plate_width =
            (cv::norm(armor.corners[1] - armor.corners[0]) +
             cv::norm(armor.corners[2] - armor.corners[3])) * 0.5;
        const double plate_height =
            (cv::norm(armor.corners[3] - armor.corners[0]) +
             cv::norm(armor.corners[2] - armor.corners[1])) * 0.5;
        const std::vector<cv::Point2f> polygon(armor.corners.begin(), armor.corners.end());
        if (plate_height < 2.0 || plate_width / plate_height < 1.2 ||
            plate_width / plate_height > 6.0 || !cv::isContourConvex(polygon) ||
            cv::contourArea(polygon) < 4.0)
          continue;
        armor.large_armor = plate_width / plate_height > 3.2;
        candidates.push_back(armor);
        boxes.emplace_back(cv::Point(cvRound(x1), cvRound(y1)),
                           cv::Point(cvRound(x2), cvRound(y2)));
        scores.push_back(confidence);
      }
    }
  }
  std::vector<Armor> armors;
  for (int class_id = 0; class_id < 14; ++class_id) {
    std::vector<cv::Rect> class_boxes;
    std::vector<float> class_scores;
    std::vector<std::size_t> indices;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      if (candidates[i].class_id != class_id) continue;
      class_boxes.push_back(boxes[i]);
      class_scores.push_back(scores[i]);
      indices.push_back(i);
    }
    std::vector<int> keep;
    cv::dnn::NMSBoxes(class_boxes, class_scores, score_threshold, 0.45f, keep);
    for (int index : keep) armors.push_back(candidates[indices[index]]);
  }
  return armors;
}

}  // namespace

bool nn_pose_available() { return pose_backend_configured(); }

std::vector<Armor> detect_pose_roi(const cv::Mat& image, const std::vector<cv::Rect>& rois,
                                   const NnProposalOptions& options) {
  if (image.empty() || image.type() != CV_8UC3) return {};
  if (!pose_backend_configured()) return {};
  const int input_size = options.input_size > 0 ? options.input_size : 640;
  std::vector<Armor> armors;
  int used = 0;
  for (const auto& raw_roi : rois) {
    if (used >= std::max(1, options.max_rois)) break;
    cv::Rect roi = raw_roi & cv::Rect(0, 0, image.cols, image.rows);
    if (roi.width < 16 || roi.height < 16) continue;
    ++used;
    const double scale = std::min(static_cast<double>(input_size) / roi.width,
                                  static_cast<double>(input_size) / roi.height);
    const int width = std::max(1, cvRound(roi.width * scale));
    const int height = std::max(1, cvRound(roi.height * scale));
    const int pad_x = (input_size - width) / 2;
    const int pad_y = (input_size - height) / 2;
    cv::Mat resized, padded(input_size, input_size, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::resize(image(roi), resized, {width, height});
    resized.copyTo(padded(cv::Rect(pad_x, pad_y, width, height)));
    const auto outputs =
        pose_forward(cv::dnn::blobFromImage(padded, 1.0 / 255.0, {}, {}, true, false));
    auto decoded = decode_outputs(outputs, input_size, static_cast<float>(scale), pad_x, pad_y,
                                  roi.x, roi.y, options.score_threshold);
    const cv::Point2f roi_center(roi.x + roi.width * 0.5f, roi.y + roi.height * 0.5f);
    const double max_offset = std::max(4.0, options.max_center_offset_ratio * roi.width);
    for (auto& armor : decoded) {
      const cv::Point2f center =
          (armor.corners[0] + armor.corners[1] + armor.corners[2] + armor.corners[3]) * 0.25f;
      if (armor.confidence < options.min_confidence) continue;
      if (!roi.contains(cv::Point(cvRound(center.x), cvRound(center.y)))) continue;
      if (std::abs(center.x - roi_center.x) > max_offset) continue;
      armors.push_back(std::move(armor));
    }
  }
  return armors;
}

}  // namespace training
