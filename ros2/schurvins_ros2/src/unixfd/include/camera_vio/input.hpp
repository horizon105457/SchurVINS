#pragma once
#include <gst/gst.h>
#include <camera_vio/session_clock.hpp>
#include <cstdint>
#include <string>
#include <vector>
#include <rkrobot/frame-meta.h>
#include <rkrobot/sensor-frame.h>

namespace camera_vio {
// Raw diagnostics, never sensor_msgs/Imu or a calibrated estimator measurement.
struct RawFrame {
  std::string stream, epoch, revision, session_token;
  std::uint64_t frame_id = 0;
  std::uint64_t skipped_groups = 0;
  bool epoch_changed = false;
  bool clock_reset = false;
  std::uint64_t session = 0;
  std::uint64_t exposure_start_unwrapped_us = 0;
  std::vector<std::uint64_t> imu_unwrapped_us;
  unsigned width = 0, height = 0;
  std::uint32_t exposure_start_us = 0, exposure_end_us = 0;
  double acceleration_scale = 0, angular_velocity_scale = 0;
  RkrobotSensorScaleUnits scale_units = RKROBOT_SENSOR_SCALE_VENDOR_UNVERIFIED;
  std::vector<RkrobotImuSample> imu;
};
// One instance per subscription. Call after gst_init(), before receiving buffers.
// Caller owns sample lifetime; inspect copies only metadata, never pixels/FDs.
class Input {
 public:
  explicit Input(std::string subscription_id = {});
  RawFrame inspect(GstSample* sample);
  // Explicit new subscription. It must also reset the estimator/tag alignment.
  void reset();
 private:
  std::string subscription_id_;
  SessionClock clock_;
  std::uint64_t session_ = 0;
  bool seen_ = false;
  std::string stream_, epoch_;
  std::uint64_t last_id_ = 0;
};
}  // namespace camera_vio
