#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <sched.h>
#include <svo/preview_matches.h>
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
  svo::PreviewMatches matches_;
  std::atomic_bool busy_{false};
  std::chrono::steady_clock::time_point next_{};
  const std::chrono::duration<double> period_;
  std::thread worker_;
  void work() {
    cpu_set_t mask;
    CPU_ZERO(&mask);
    for(int i=0;i<4;++i) CPU_SET(i,&mask);
    if(sched_setaffinity(0,sizeof(mask),&mask)!=0)
      RCLCPP_WARN(rclcpp::get_logger("preview"),"preview affinity unavailable");
    std::unique_lock<std::mutex> lock(mutex_);
    cv::Mat canvas;
    for (;;) {
      ready_.wait(lock, [&] { return stop_ || !latest_[0].empty(); });
      if (stop_)
        return;
      auto eyes = std::move(latest_);
      auto stamp = stamp_;
      const auto& matches=matches_;
      lock.unlock();
      try {
        canvas.create(eyes[0].rows, eyes[0].cols + eyes[1].cols, CV_8UC3);
        for(size_t i=0;i<2;++i) {
          auto eye=canvas(cv::Rect(int(i)*eyes[0].cols,0,eyes[i].cols,eyes[i].rows));
          cv::cvtColor(eyes[i],eye,cv::COLOR_GRAY2BGR);
          const auto& m=matches[i];
          for(size_t j=0;j<m.stored;++j) {
            const auto& p=m.points[j];
            if(p.has_previous) cv::circle(eye,p.previous,4,{255,128,0},1);
            cv::drawMarker(eye,p.predicted,{0,220,255},cv::MARKER_CROSS,7,1);
            cv::circle(eye,p.measured,2,{0,255,0},-1);
          }
          auto label=std::string(i?"R ":"L ")+std::to_string(m.matched)+"/"+std::to_string(m.trials);
          cv::putText(eye,label,{8,24},cv::FONT_HERSHEY_SIMPLEX,0.65,{0,0,0},3);
          cv::putText(eye,label,{8,24},cv::FONT_HERSHEY_SIMPLEX,0.65,{255,255,255},1);
        }
        Msg msg;
        msg.header.stamp = rclcpp::Time(stamp);
        msg.format = "bgr8; jpeg compressed bgr8";
        if (cv::imencode(".jpg", canvas, msg.data,
                         {cv::IMWRITE_JPEG_QUALITY, 70}))
          publisher_->publish(msg);
      } catch (const std::exception &e) {
        RCLCPP_WARN(rclcpp::get_logger("preview"), "%s", e.what());
      }
      lock.lock();
      busy_.store(false);
    }
  }

public:
  Preview(rclcpp::Node &node, double hz)
      : publisher_(
            node.create_publisher<Msg>("/vio/debug/stereo/compressed",
                                       rclcpp::SensorDataQoS().keep_last(1))),
        period_(1.0/hz), worker_([this] { work(); }) {}
  bool begin() {
    auto now=std::chrono::steady_clock::now();
    if(now<next_ || busy_.load()) return false;
    const auto interval=std::chrono::duration_cast<std::chrono::steady_clock::duration>(period_);
    // Preserve phase across camera-frame quantization; never catch up after a stall.
    next_ = now-next_ >= interval ? now+interval : next_+interval;
    if(!publisher_->get_subscription_count()) return false;
    for(auto& eye:matches_) eye.stored=eye.matched=eye.trials=eye.previous_count=0;
    svo::preview_matches=&matches_;
    return true;
  }
  void offer(const std::array<cv::Mat,2>& eyes,int64_t stamp) {
    svo::preview_matches=nullptr;
    std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock);
    if(!lock) return;
    busy_.store(true);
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
