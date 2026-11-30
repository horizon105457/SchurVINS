#pragma once
#include <array>
#include <cstdint>
#include <cstddef>
#include <stdexcept>

namespace camera_vio {
// Copy per batch; commit only after the complete group has been validated.
struct ImuBoundary {
  std::uint64_t time = 0;
  std::array<std::int16_t, 6> axes{};
  bool seen = false;

  bool accept(std::uint64_t next, const std::array<std::int16_t, 6>& values,
              bool first_in_batch, std::uint64_t max_gap) {
    if (next == 0) throw std::runtime_error("invalid IMU time");
    if (seen && next == time) {
      if (first_in_batch && values == axes) return false;
      throw std::runtime_error("IMU duplicate/conflicting boundary: end input session");
    }
    if (seen && (next < time || next - time > max_gap))
      throw std::runtime_error("IMU reversal/gap: end input session");
    time = next; axes = values; seen = true;
    return true;
  }
};
struct TimedImu {
  std::uint64_t time = 0;
  std::array<std::int16_t, 6> axes{};
};

// Retain at most one maximum-size batch of accepted raw samples. Only a
// strictly ordered prefix matching that exact history can overlap a batch.
template<std::size_t Capacity>
class ImuBatch {
 public:
  static_assert(Capacity > 0);
  using Samples = std::array<TimedImu, Capacity>;

  struct Filtered {
    Samples samples{};
    std::size_t count = 0;
    std::size_t overlaps = 0;
  };

  Filtered accept(const Samples& samples, std::size_t size, std::uint64_t max_gap, std::uint64_t jitter_us = 3334) {
    if (size == 0 || size > Capacity || max_gap == 0)
      throw std::runtime_error("invalid IMU batch size or gap");
    auto next = *this;
    Filtered result;
    for (std::size_t i = 0; i < size; ++i) {
      const auto& sample = samples[i];
      if (sample.time == 0)
        throw std::runtime_error("unordered IMU batch: end input session");
      if (next.boundary_.seen && sample.time <= next.boundary_.time) {
        bool known = false;
        for (const auto& prior : next.recent_) {
          if (sample.time != prior.time) continue;
          if (sample.axes != prior.axes)
            throw std::runtime_error("conflicting IMU overlap: end input session");
          known = true;
          break;
        }
        if (!known && next.boundary_.time - sample.time > jitter_us) throw std::runtime_error("unknown older IMU sample: end input session");
        ++result.overlaps;
      } else {
        next.boundary_.accept(sample.time, sample.axes, false, max_gap);
        next.recent_[next.cursor_] = sample;
        next.cursor_ = (next.cursor_ + 1) % Capacity;
        result.samples[result.count++] = sample;
      }
    }
    *this = next;
    return result;
  }

 private:
  ImuBoundary boundary_{};
  Samples recent_{};
  std::size_t cursor_ = 0;
};
}  // namespace camera_vio
