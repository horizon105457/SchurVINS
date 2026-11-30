#include <camera_vio/input.hpp>
#include <gst/video/video.h>
#include <cmath>
#include <stdexcept>

namespace camera_vio {
namespace {
void require(bool value, const char* reason) {
  if (!value) throw std::runtime_error(reason);
}
std::string take_error(GError* error, const char* fallback) {
  std::string text = error ? error->message : fallback;
  if (error) g_error_free(error);
  return text;
}
}
Input::Input(std::string subscription_id) {
  require(gst_is_initialized(), "gst_init required before camera_vio::Input");
  if (subscription_id.empty()) {
    gchar* token = g_uuid_string_random();
    g_strdelimit(token, "-", '_'); subscription_id = token; g_free(token);
  }
  require(subscription_id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") == std::string::npos,
          "invalid subscription identifier");
  subscription_id_ = std::move(subscription_id);
  rkrobot_camera_frame_meta_register();
  rkrobot_sensor_frame_meta_register();
}
void Input::reset() {
  clock_.clear();
  ++session_;
  seen_ = false;
  stream_.clear();
  epoch_.clear();
  last_id_ = 0;
}
RawFrame Input::inspect(GstSample* sample) {
  require(sample != nullptr, "missing camera sample");
  GstBuffer* buffer = gst_sample_get_buffer(sample);
  GstCaps* caps = gst_sample_get_caps(sample);
  GstVideoInfo info;
  gst_video_info_init(&info);
  require(buffer && caps && gst_video_info_from_caps(&info, caps), "invalid video sample");
  require(GST_VIDEO_INFO_FORMAT(&info) == GST_VIDEO_FORMAT_NV12, "expected native NV12");
  RkrobotCameraFrame frame{};
  RkrobotSensorFrame sensor{};
  GError* error = nullptr;
  if (!rkrobot_camera_frame_meta_read(buffer, &frame, &error))
    throw std::runtime_error(take_error(error, "missing frame identity"));
  if (!rkrobot_sensor_frame_meta_read(buffer, &sensor, &error))
    throw std::runtime_error(take_error(error, "missing sensor V2 metadata"));
  require(frame.stream_id && *frame.stream_id && frame.stream_epoch && *frame.stream_epoch,
          "missing stream/epoch");
  require(frame.config_revision && *frame.config_revision, "missing configuration revision");
  require(sensor.imu_count <= RKROBOT_SENSOR_MAX_IMU_SAMPLES &&
          (sensor.imu_count == 0 || sensor.imu != nullptr), "invalid IMU span");
  require(std::isfinite(sensor.acceleration_scale) && std::isfinite(sensor.angular_velocity_scale),
          "non-finite vendor scale");
  require(!seen_ || stream_ == frame.stream_id, "subscription changed stream without reset");
  RawFrame result;
  result.stream = frame.stream_id;
  result.epoch = frame.stream_epoch;
  result.revision = frame.config_revision;
  result.frame_id = frame.frame_id;
  result.epoch_changed = seen_ && epoch_ != result.epoch;
  if (seen_ && !result.epoch_changed) {
    require(result.frame_id > last_id_, "duplicate or reversed frame identity");
    result.skipped_groups = result.frame_id - last_id_ - 1;
  }
  result.width = GST_VIDEO_INFO_WIDTH(&info);
  result.height = GST_VIDEO_INFO_HEIGHT(&info);
  result.exposure_start_us = sensor.exposure_start_us;
  result.exposure_end_us = sensor.exposure_end_us;
  result.acceleration_scale = sensor.acceleration_scale;
  result.angular_velocity_scale = sensor.angular_velocity_scale;
  result.scale_units = sensor.scale_units;
  if (sensor.imu_count) result.imu.assign(sensor.imu, sensor.imu + sensor.imu_count);
  auto next_clock = clock_;
  if (result.epoch_changed) next_clock.clear();
  const auto stamp = next_clock.observe(sensor.exposure_start_us);
  result.clock_reset = stamp.reset;
  result.session = session_ + (result.epoch_changed || result.clock_reset ? 1 : 0);
  result.session_token = "s_" + subscription_id_ + "/g" + std::to_string(result.session);
  result.exposure_start_unwrapped_us = stamp.us;
  for (const auto& imu : result.imu)
    result.imu_unwrapped_us.push_back(next_clock.near(imu.device_time_us));
  clock_ = next_clock;
  session_ = result.session;
  // Commit cursor only after validation and successful copies. A group gap is
  // observable but is not proof of how many IMU samples were lost.
  stream_ = result.stream;
  epoch_ = result.epoch;
  last_id_ = result.frame_id;
  seen_ = true;
  return result;
}
}  // namespace camera_vio
