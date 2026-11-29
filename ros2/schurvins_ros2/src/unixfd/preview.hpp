#pragma once
#include <array>
#include <condition_variable>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <thread>
class Preview {
  using Msg = sensor_msgs::msg::CompressedImage;
  rclcpp::Publisher<Msg>::SharedPtr publisher_;
  std::mutex mutex_;
  std::condition_variable ready_;
  bool stop_ = false;
  std::array<cv::Mat, 2> latest_;
  int64_t stamp_ = 0;
  std::thread worker_;
  void work() {
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
      ready_.wait(lock, [&] { return stop_ || !latest_[0].empty(); });
      if (stop_)
        return;
      auto eyes = std::move(latest_);
      auto stamp = stamp_;
      lock.unlock();
      try {
        cv::Mat left, right, canvas;
        cv::resize(eyes[0], left, {}, 0.25, 0.25, cv::INTER_AREA);
        cv::resize(eyes[1], right, {}, 0.25, 0.25, cv::INTER_AREA);
        cv::hconcat(left, right, canvas);
        Msg msg;
        msg.header.stamp = rclcpp::Time(stamp);
        msg.format = "mono8; jpeg compressed mono8";
        if (cv::imencode(".jpg", canvas, msg.data,
                         {cv::IMWRITE_JPEG_QUALITY, 70}))
          publisher_->publish(msg);
      } catch (const std::exception &e) {
        RCLCPP_WARN(rclcpp::get_logger("preview"), "%s", e.what());
      }
      lock.lock();
      ready_.wait_for(lock, std::chrono::milliseconds(150),
                      [&] { return stop_; });
      if (stop_)
        return;
    }
  }

public:
  explicit Preview(rclcpp::Node &node)
      : publisher_(
            node.create_publisher<Msg>("/vio/debug/stereo/compressed",
                                       rclcpp::SensorDataQoS().keep_last(1))),
        worker_([this] { work(); }) {}
  void offer(const std::array<cv::Mat, 2> &eyes, int64_t stamp) {
    if (!publisher_->get_subscription_count())
      return;
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock)
      return;
    latest_ = eyes;
    stamp_ = stamp;
    ready_.notify_one();
  }
  ~Preview() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    ready_.notify_one();
    worker_.join();
  }
};
