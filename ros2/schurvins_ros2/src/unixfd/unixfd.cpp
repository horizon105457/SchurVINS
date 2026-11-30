#include <cstddef>
#include "im2d.h"
#include <hexbot_vio/tag_initialization.hpp>
#include "input_layout.hpp"

#include <opencv2/imgproc.hpp>
#include "dds_input.hpp"
#include "native_input.hpp"
#include "preview.hpp"
#include "receiver.hpp"
#include <camera_vio/imu_boundary.hpp>
#include <camera_vio/input.hpp>
#include <filesystem>
#include <fstream>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <glog/logging.h>
#include <gst/app/gstappsink.h>
#include <gst/video/video.h>
#include <iomanip>
#include <iostream>
#include <optional>
#include <rkrobot/receiver-policy.h>
#include <schurvins/session.hpp>
#include <yaml-cpp/yaml.h>

using Clock = std::chrono::steady_clock;
double now() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}
double running_age_ms(GstElement *pipeline, GstSample *sample) {
  auto pts = GST_BUFFER_PTS(gst_sample_get_buffer(sample));
  auto seg = gst_sample_get_segment(sample);
  if (!GST_CLOCK_TIME_IS_VALID(pts) || !seg || seg->format != GST_FORMAT_TIME)
    return NAN;
  auto frame = gst_segment_to_running_time(seg, GST_FORMAT_TIME, pts);
  auto current = gst_element_get_current_running_time(pipeline);
  if (!GST_CLOCK_TIME_IS_VALID(frame) || !GST_CLOCK_TIME_IS_VALID(current) ||
      current < frame)
    return NAN;
  return (current - frame) * 1e-6;
}
struct Pair {
  std::array<cv::Mat, 2> eyes;
  int64_t stamp;
  double received, source_age;
};
void run(const rclcpp::Node::SharedPtr &node) {
  auto config = node->declare_parameter<std::string>("config_file", "");
  auto calibration =
      node->declare_parameter<std::string>("calibration_file", "");
  auto settings = node->declare_parameter<std::string>("site_file", "");
  auto trace = node->declare_parameter<std::string>("trace_dir", "trace");
  auto limit = node->declare_parameter<int>("max_groups", 0);
  auto site = YAML::LoadFile(settings)["/schurvins"]["ros__parameters"];
  cv::setNumThreads(1);
  schurvins::Session core(config, calibration, trace);
  hexbot_vio::TagInitialization tag(*node,core.rig());
  const bool track_tag = node->get_parameter("tag_id").as_int() >= 0;
  auto pose =
      node->create_publisher<geometry_msgs::msg::PoseStamped>("/vio/pose", rclcpp::QoS(1).reliable());
  std::unique_ptr<Preview> preview;
  if (node->declare_parameter<bool>("debug_preview", false)) {
    const auto hz=node->declare_parameter<double>("preview_hz",7.0);
    if (!(hz>=5.0 && hz<=10.0)) throw std::invalid_argument("preview_hz must be 5..10");
    preview = std::make_unique<Preview>(*node,hz);
  }
  std::ofstream metrics(std::filesystem::path(trace) / "groups.csv");
  std::ofstream outputs(std::filesystem::path(trace) / "outputs.csv");
  metrics << "id,stamp_ns,raw_imu,accepted,overlap,source_age_ms,meta_ms,copy_"
             "ms,imu_ms\n"
          << std::setprecision(12);
  outputs
      << "stamp_ns,core_ms,pose,age_at_output_ms,receipt_to_output_ms,x,y,z,qx,qy,qz,qw\n"
      << std::setprecision(12);
  if (!metrics || !outputs)
    throw std::runtime_error("cannot open trace");
  std::optional<Pair> pending;
  std::ofstream imu_trace;
  if (node->declare_parameter<bool>("imu_diagnostics", false)) {
    imu_trace.open(std::filesystem::path(trace) / "imu.csv");
    require(imu_trace.is_open(), "Cannot open IMU diagnostics");
    imu_trace << "stamp_ns,ax,ay,az,wx,wy,wz\n" << std::setprecision(12);
  }
  auto cameras = YAML::LoadFile(calibration)["cameras"];
  const auto width = cameras[0]["camera"]["image_width"].as<int>();
  const auto height = cameras[0]["camera"]["image_height"].as<int>();
  require(width > 0 && width % 16 == 0 && height > 0 && height % 2 == 0, "Invalid RGA dimensions");
  double acc = site["acceleration_si_per_count"].as<double>(),
         gyro = site["angular_velocity_si_per_count"].as<double>();
  if (!(acc > 0 && gyro > 0))
    throw std::invalid_argument("invalid IMU scale");
  camera_vio::StereoRoi roi(site["stereo_roi"].as<std::vector<int64_t>>());
  using Clock = std::chrono::steady_clock;
  using Sample = std::unique_ptr<GstSample, decltype(&gst_sample_unref)>;
  auto control = site["control_socket"].as<std::string>();
  auto socket =
      (std::filesystem::path(control).parent_path() / "video.sock").string();
  camera_vio::Input input;
  Pipeline pipeline;
  auto *source = pipeline.add("unixfdsrc");
  auto *sink = pipeline.add("appsink");
  g_object_set(source, "socket-path", socket.c_str(), nullptr);
  g_object_set(sink, "max-buffers", 1u, "drop", TRUE, nullptr);
  require(gst_element_link(source, sink), "UnixFD receiver link failed");
  require(gst_element_set_state(pipeline.value, GST_STATE_PLAYING) !=
              GST_STATE_CHANGE_FAILURE,
          "UnixFD receiver start failed");
  std::unique_ptr<Status> status;
  const auto deadline = Clock::now() + std::chrono::seconds(8);
  while (!status) {
    auto attempt = std::make_unique<Status>();
    try {
      attempt->load(control.c_str());
      status = std::move(attempt);
    } catch (const std::runtime_error &) {
      if (Clock::now() >= deadline)
        throw;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  const char *stream = nullptr, *epoch = nullptr, *endpoint = nullptr,
             *factory = nullptr;
  require(
      g_variant_lookup(status->value, "stream_id", "&s", &stream) &&
          g_variant_lookup(status->value, "stream_epoch", "&s", &epoch) &&
          g_variant_lookup(status->value, "video_endpoint", "&s", &endpoint) &&
          socket == endpoint &&
          g_variant_lookup(status->value, "source_factory", "&s", &factory) &&
          std::strcmp(factory, "rkrobotscamsrc") == 0,
      "Unexpected camera source");
  camera_vio::NativeIdentity identity(stream, epoch);
  std::unique_ptr<GVariant, decltype(&g_variant_unref)> startup(
      g_variant_lookup_value(status->value, "startup_configuration",
                             G_VARIANT_TYPE_VARDICT),
      g_variant_unref);
  GError *error = nullptr;
  const bool configured =
      rkrobot_camera_receiver_apply_policy(sink, startup.get(), &error);
  const std::string detail = error ? error->message : "Invalid receiver policy";
  g_clear_error(&error);
  if (!configured)
    throw std::runtime_error(detail);
  std::unique_ptr<GstBus, decltype(&gst_object_unref)> bus(
      gst_element_get_bus(pipeline.value), gst_object_unref);
  const auto check_source = [&] {
    require(!g_dbus_connection_is_closed(status->peer),
            "Camera owner disconnected");
    auto *msg = gst_bus_pop_filtered(
        bus.get(), GstMessageType(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
    if (msg) {
      std::string why = "Camera EOS";
      if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
        GError *err = nullptr;
        gst_message_parse_error(msg, &err, nullptr);
        why = err ? err->message : "Camera error";
        g_clear_error(&err);
      }
      gst_message_unref(msg);
      throw std::runtime_error(why);
    }
  };
  using Batch = camera_vio::ImuBatch<RKROBOT_SENSOR_MAX_IMU_SAMPLES>;
  Batch filter;

  auto last_sample = Clock::now();
  for (int count = 0; rclcpp::ok() && (!limit || count < limit);) {
    check_source();
    Sample sample(
        gst_app_sink_try_pull_sample(GST_APP_SINK(sink), 100 * GST_MSECOND),
        gst_sample_unref);

    check_source();
    if (!sample) {
      require(Clock::now() - last_sample < std::chrono::seconds(2),
              "UnixFD source timed out");
      continue;
    }
    last_sample = Clock::now();
    ++count;
    const auto t = now();
    const auto pts_age = running_age_ms(pipeline.value, sample.get());
    const auto raw = input.inspect(sample.get());
    if (raw.skipped_groups)
      std::cerr << "gap_before_frame=" << raw.frame_id
                << " missing=" << raw.skipped_groups << std::endl;
    identity.accept(raw.stream, raw.epoch, raw.revision, raw.clock_reset,
                    raw.skipped_groups);
    require(raw.width == camera_vio::StereoRoi::width &&
                raw.height == camera_vio::StereoRoi::height,
            "Unexpected packed USB stereo geometry");
    Batch::Samples samples{};
    for (size_t i = 0; i < raw.imu.size(); ++i) {
      const auto &value = raw.imu[i];
      samples[i] = {raw.imu_unwrapped_us[i],
                    {value.acceleration_raw[0], value.acceleration_raw[1],
                     value.acceleration_raw[2], value.angular_velocity_raw[0],
                     value.angular_velocity_raw[1],
                     value.angular_velocity_raw[2]}};
    }
    const auto accepted_imu = filter.accept(
        samples, raw.imu.size(), site["max_imu_gap_us"].as<unsigned>());
    std::array<int64_t, RKROBOT_SENSOR_MAX_IMU_SAMPLES> stamps{};
    for (size_t i = 0; i < accepted_imu.count; ++i)
      stamps[i] = camera_vio::device_ns(accepted_imu.samples[i].time);
    const double meta_end = now();
    Pair pair;
    pair.received = t;
    pair.source_age = pts_age;
    pair.stamp = camera_vio::device_ns(raw.exposure_start_unwrapped_us);
    {
      auto *meta =
          gst_buffer_get_video_meta(gst_sample_get_buffer(sample.get()));
      require(meta && meta->format == GST_VIDEO_FORMAT_NV12 &&
                  meta->n_planes == 2 && meta->width == raw.width &&
                  meta->height == raw.height,
              "Explicit matching NV12 metadata required");
      GstVideoInfo info{};
      require(gst_video_info_from_caps(&info,gst_sample_get_caps(sample.get())), "invalid caps");
      camera_vio::DirectSource layout{};
      const char* reason=nullptr;
      if (!camera_vio::direct_source(gst_sample_get_buffer(sample.get()),info,layout,reason))
        throw std::runtime_error(reason);
      auto src=wrapbuffer_fd_t(layout.fd,layout.stride,layout.rows,layout.stride,layout.rows,RK_FORMAT_YCbCr_420_SP);
      for(int eye=0;eye<2;++eye){
        cv::Mat storage(height * 3 / 2,width,CV_8UC1);
        auto dst=wrapbuffer_virtualaddr_t(storage.data,width,height,width,height,RK_FORMAT_YCbCr_420_SP);
        im_rect crop{int(layout.x+roi.x(eye)),int(layout.y+roi.y(eye)),int(roi.cols()),int(roi.rows())};
        auto st=improcess(src,dst,{},crop,{0,0,width,height},{},-1,nullptr,nullptr,IM_SYNC);
        if(st!=IM_STATUS_SUCCESS) throw std::runtime_error(imStrError(st));
        pair.eyes[eye]=storage.rowRange(0,height);
      }
    }
    sample.reset();
    const double copied = now();

    for (size_t i = 0; i < accepted_imu.count; ++i) {
      const auto &v = accepted_imu.samples[i].axes;
      if (imu_trace.is_open())
        imu_trace << stamps[i] << ',' << v[0]*acc << ',' << v[1]*acc << ',' << v[2]*acc
                  << ',' << v[3]*gyro << ',' << v[4]*gyro << ',' << v[5]*gyro << '\n';
      core.imu(stamps[i], {v[3] * gyro, v[4] * gyro, v[5] * gyro},
               {v[0] * acc, v[1] * acc, v[2] * acc});
    }
    const double imu_end = now();
    auto process = [&](Pair &frame) {
      double started = now();
      std::array<cv::Mat, 2> preview_planes;
      const bool preview_frame=preview && preview->begin();
      if (preview_frame || track_tag) preview_planes = frame.eyes; // Read-only lifetime across ownership transfer.
      auto result = core.stereo(frame.stamp, std::move(frame.eyes));
      const double solved = now();
      if (result) {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp = rclcpp::Time(frame.stamp);
        msg.header.frame_id = "vio_world";
        auto &p = msg.pose.position;
        auto &q = msg.pose.orientation;
        p.x = result->xyz[0];
        p.y = result->xyz[1];
        p.z = result->xyz[2];
        q.x = result->xyzw[0];
        q.y = result->xyzw[1];
        q.z = result->xyzw[2];
        q.w = result->xyzw[3];
        pose->publish(msg);
      }
      const double elapsed = (now() - frame.received) * 1000;
      outputs << frame.stamp << ',' << (solved - started) * 1000 << ','
              << bool(result) << ',' << frame.source_age + elapsed << ','
              << elapsed;
      if (result) {
        for (double x : result->xyz)
          outputs << ',' << x;
        for (double q : result->xyzw) outputs << ',' << q;
      } else
        outputs << ",nan,nan,nan,nan,nan,nan,nan";
      outputs << '\n';
      if (track_tag) {
        Eigen::Isometry3d body=Eigen::Isometry3d::Identity();
        if (result) {
          const auto& q=result->xyzw;
          body.linear()=Eigen::Quaterniond(q[3],q[0],q[1],q[2]).toRotationMatrix();
          body.translation()=Eigen::Map<const Eigen::Vector3d>(result->xyz.data());
        }
        tag.process(result ? preview_planes[0] : cv::Mat(),preview_planes[1],
                    rclcpp::Time(frame.stamp),body,result && core.visualUpdateEdges()>=20);
      }
      if (preview_frame)
        preview->offer(preview_planes, frame.stamp);
    };
    metrics << raw.frame_id << ',' << pair.stamp << ',' << raw.imu.size() << ','
            << accepted_imu.count << ',' << accepted_imu.overlaps << ','
            << pts_age << ',' << (meta_end - t) * 1000 << ','
            << (copied - meta_end) * 1000 << ',' << (imu_end - copied) * 1000
            << '\n';
    if (pending) {
      if (!core.covered(pending->stamp))
        throw std::runtime_error(
            "IMU failed to cover previous frame after next packet");
      process(*pending);
      pending.reset();
    }
    if (core.covered(pair.stamp))
      process(pair);
    else
      pending = std::move(pair);
  }
}
int main(int argc, char **argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  gst_init(nullptr, nullptr);
  require(gst_video_meta_get_info() != nullptr, "missing GstVideoMeta");
  rclcpp::init(argc, argv);
  try {
    run(std::make_shared<rclcpp::Node>("schurvins"));
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
