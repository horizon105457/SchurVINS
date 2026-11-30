#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace camera_vio {

inline int64_t device_ns(uint64_t us) {
    constexpr auto limit = (uint64_t{std::numeric_limits<int32_t>::max()} + 1) * 1000000 - 1;
    if (us > limit) throw std::runtime_error("Device timestamp is outside ROS time range");
    return static_cast<int64_t>(us * 1000);
}

class NativeIdentity {
 public:
    NativeIdentity(std::string stream, std::string epoch)
        : stream_(std::move(stream)), epoch_(std::move(epoch)) {
        if (stream_.empty() || epoch_.empty()) throw std::runtime_error("Missing source identity");
    }

    void accept(const std::string& stream, const std::string& epoch, const std::string& revision,
                bool clock_reset, uint64_t skipped) {
        if (stream != stream_ || epoch != epoch_ || clock_reset || revision.empty() ||
            (!revision_.empty() && revision != revision_))
            throw std::runtime_error("USB source identity or timebase changed");
        if (skipped) throw std::runtime_error("USB source group gap; IMU coverage is unproven");
        if (revision_.empty()) revision_ = revision;
    }

 private:
    std::string stream_, epoch_, revision_;
};

}  // namespace camera_vio
