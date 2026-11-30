#pragma once
#include <array>
#include <opencv2/core/types.hpp>

namespace svo {
struct PreviewMatch {
  cv::Point2f previous, predicted, measured;
  bool has_previous;
};
struct PreviewEye {
  std::array<PreviewMatch,256> points;
  size_t stored=0, matched=0, trials=0;
  std::array<std::pair<int,cv::Point2f>,256> previous;
  size_t previous_count=0;
};
using PreviewMatches = std::array<PreviewEye,2>;
extern thread_local PreviewMatches* preview_matches;
}
