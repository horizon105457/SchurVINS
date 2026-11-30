#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace camera_vio {

enum class Coverage { wait, ready, drop_image, invalid_session };

class InputTiming {
 public:
  InputTiming(std::string token, int64_t delay_ns, int64_t max_gap_ns)
      : token_(std::move(token)), delay_ns_(delay_ns), max_gap_ns_(max_gap_ns) {}

  bool announce(const std::string& token) {
    if (token != token_) valid_ = false;
    confirmed_ = valid_;
    return valid_;
  }

  bool addImu(int64_t stamp) {
    if (stamp < 0 || (latest_ >= 0 && (stamp <= latest_ || stamp - latest_ > max_gap_ns_)))
      valid_ = false;
    if (!valid_) return false;
    if (first_ < 0) first_ = stamp;
    latest_ = stamp;
    return true;
  }

  Coverage coverage(int64_t image) const {
    if (!valid_) return Coverage::invalid_session;
    if (!confirmed_ || first_ < 0) return Coverage::wait;
    const auto corrected = image - delay_ns_;
    if (corrected < first_) return Coverage::drop_image;
    if (previous_image_ >= 0) {
      const auto interval = image - previous_image_;
      // At least one distinct IMU sample strictly inside the integration
      // interval is guaranteed when it exceeds the largest allowed IMU gap.
      if (interval <= max_gap_ns_) return Coverage::drop_image;
    }
    return latest_ < corrected ? Coverage::wait : Coverage::ready;
  }

  void commit(int64_t image) { previous_image_ = image; }

 private:
  std::string token_;
  int64_t delay_ns_, max_gap_ns_;
  int64_t first_ = -1, latest_ = -1, previous_image_ = -1;
  bool confirmed_ = false, valid_ = true;
};

inline bool currentPose(bool accepted, int64_t state_stamp, int64_t input_stamp) {
  return accepted && state_stamp == input_stamp;
}

class StereoRoi {
 public:
  static constexpr size_t width = 3840, height = 1200;
  static constexpr size_t bytes = width * height * 3 / 2;

  explicit StereoRoi(const std::vector<int64_t>& roi) {
    if (roi.size() != rect_.size() || std::any_of(roi.begin(), roi.end(), [](int64_t n) {
          return n < 0 || n > static_cast<int64_t>(width);
        }))
      throw std::invalid_argument("Invalid stereo_roi coordinates");
    std::copy(roi.begin(), roi.end(), rect_.begin());
    if (!cols() || !rows() || rect_[0] + cols() > width / 2 || rect_[2] < width / 2 ||
        rect_[2] + cols() > width || rect_[1] + rows() > height || rect_[3] + rows() > height)
      throw std::invalid_argument("Stereo ROI must fit in each native eye");
  }

  bool matches(size_t w, size_t h, size_t stride, size_t count) const {
    return w == width && stride == width && h == height && count == bytes;
  }

  size_t cols() const { return rect_[4]; }
  size_t rows() const { return rect_[5]; }
  size_t x(size_t eye) const { return rect_[eye * 2]; }
  size_t y(size_t eye) const { return rect_[eye * 2 + 1]; }

  std::vector<uint8_t> copyY(const uint8_t* pixels, size_t eye) const {
    std::vector<uint8_t> data(cols() * rows());
    for (size_t y = 0; y < rows(); ++y) {
      const auto* row = pixels + (rect_[eye * 2 + 1] + y) * width + rect_[eye * 2];
      std::copy_n(row, cols(), data.data() + y * cols());
    }
    return data;
  }

 private:
  std::array<size_t, 6> rect_{};
};

}  // namespace camera_vio
