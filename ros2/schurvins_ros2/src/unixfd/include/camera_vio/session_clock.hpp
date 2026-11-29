#pragma once
#include <cstdint>
#include <stdexcept>
namespace camera_vio {
// Device microseconds only, not ROS/system time. Consecutive observations must
// be less than half a uint32 period apart; ambiguous gaps fail closed.
class SessionClock {
 public:
  struct Result { std::uint64_t us; bool reset; };
  Result observe(std::uint32_t raw) {
    if (!seen_) { seen_ = true; last_ = raw; time_ = (1ULL << 32) + raw; return {time_, false}; }
    const auto delta = static_cast<std::uint32_t>(raw - last_);
    if (delta == 0 || delta >= (1U << 31)) {
      last_ = raw; time_ = (1ULL << 32) + raw;
      return {time_, true};
    }
    last_ = raw; time_ += delta;
    return {time_, false};
  }
  std::uint64_t near(std::uint32_t raw) const {
    if (!seen_) throw std::logic_error("clock has no exposure anchor");
    const auto delta = static_cast<std::uint32_t>(raw - last_);
    if (delta == (1U << 31)) throw std::runtime_error("ambiguous device timestamp");
    return delta < (1U << 31) ? time_ + delta : time_ - ((1ULL << 32) - delta);
  }
  void clear() { seen_ = false; }
 private:
  bool seen_ = false;
  std::uint32_t last_ = 0;
  std::uint64_t time_ = 0;
};
}
