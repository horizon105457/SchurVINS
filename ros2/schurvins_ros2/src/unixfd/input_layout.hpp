#pragma once

#include <rkrobot/video-layout.h>
#include <algorithm>
#include <climits>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace camera_vio {
struct DirectSource {
    int fd = -1;
    int allocation_bytes = 0;
    int stride = 0, rows = 0, x = 0, y = 0;
};

// Public admission checks logical planes first. This stricter hardware adapter
// resolves native GstMemory base + plane skip into an FD-relative RGA ROI.
// Single allocation only: multiple memories (including FD aliases) use packing.
inline bool direct_source(GstBuffer *buffer, const GstVideoInfo &info,
                          DirectSource &out, const char *&reason) {
    const auto *meta = gst_buffer_get_video_meta(buffer);
    if (gst_buffer_get_video_crop_meta(buffer)) {
        reason = "VideoCropMeta needs an explicit upstream crop"; return false;
    }
    if (gst_buffer_n_memory(buffer) != 1 || !meta || meta->stride[0] != meta->stride[1]) {
        reason = "multiple memories or different plane strides"; return false;
    }
    auto *memory = gst_buffer_peek_memory(buffer, 0);
    if (!gst_is_dmabuf_memory(memory)) { reason = "memory is not DMABUF"; return false; }
    gsize base = 0, maximum = 0;
    const gsize size = gst_memory_get_sizes(memory, &base, &maximum);
    gsize physical[2]{};
    for (guint p = 0; p < 2; ++p) {
        const gsize rows = GST_VIDEO_INFO_COMP_HEIGHT(&info, p);
        const gsize bytes = gsize(GST_VIDEO_INFO_COMP_WIDTH(&info, p)) * GST_VIDEO_INFO_COMP_PSTRIDE(&info, p);
        guint first = 0, count = 0; gsize skip = 0;
        const gsize span = (rows - 1) * gsize(meta->stride[p]) + bytes;
        if (!gst_buffer_find_memory(buffer, meta->offset[p], span, &first, &count, &skip) ||
            first || count != 1 || base > maximum || size > maximum - base ||
            skip > size || span > size - skip) {
            reason = "plane is not contained in one native memory"; return false;
        }
        physical[p] = base + skip;
    }
    const gsize stride = meta->stride[0];
    if (!stride || stride % 16 || stride > 32768 || maximum > INT_MAX) {
        reason = "RGA stride/alignment/allocation limit"; return false;
    }
    const gsize x = physical[0] % stride, y = physical[0] / stride;
    if (x % 2 || y % 2 || x + GST_VIDEO_INFO_WIDTH(&info) > stride || y > 8192) {
        reason = "RGA source ROI alignment/bounds"; return false;
    }
    const gsize uv_roi = (y / 2) * stride + x;
    if (physical[1] < uv_roi || (physical[1] - uv_roi) % stride) {
        reason = "UV plane does not match implicit RGA NV12 placement"; return false;
    }
    const gsize rows = (physical[1] - uv_roi) / stride;
    if (rows % 2 || rows < y + GST_VIDEO_INFO_HEIGHT(&info) || rows > 8192 ||
        stride * rows * 3 / 2 > maximum) {
        reason = "NV12 storage rows/allocation bounds"; return false;
    }
    out = {gst_dmabuf_memory_get_fd(memory), static_cast<int>(maximum),
           static_cast<int>(stride), static_cast<int>(rows), static_cast<int>(x), static_cast<int>(y)};
    reason = nullptr; return true;
}

}  // namespace camera_vio
