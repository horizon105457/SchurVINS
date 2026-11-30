#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <opencv2/core/mat.hpp>

namespace vk { namespace cameras { class NCamera; } }
namespace schurvins {
struct Pose {
  std::array<double,3> xyz;
  std::array<double,4> xyzw;
};
class Session {
 public:
  Session(const std::string& config, const std::string& calibration, const std::string& trace);
  ~Session();
  const vk::cameras::NCamera& rig() const;
  size_t visualUpdateEdges() const;
  void imu(int64_t ns, const std::array<double,3>& gyro, const std::array<double,3>& accel);
  bool covered(int64_t image_ns) const;
  std::optional<Pose> stereo(int64_t ns, std::array<cv::Mat,2>&& eyes);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
