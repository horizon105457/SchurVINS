#pragma once

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <string_view>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

namespace camera_vio {

inline cv::Ptr<cv::aruco::Dictionary> tag_dictionary(std::string_view family) {
  if (family == "tag36h11")
    return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  if (family != "36h12")
    throw std::invalid_argument("tag_family must be tag36h11 or 36h12 (ArUco MIP)");
  static constexpr unsigned char bytes[] = {
#include "detail/mip36h12_bytes.inc"
  };
  static_assert(sizeof(bytes) == 250 * 5 * 4);
  const cv::Mat dictionary(250, 5, CV_8UC4, const_cast<unsigned char*>(bytes));
  // At most five corrected bits keeps the radius below half the minimum distance.
  return cv::makePtr<cv::aruco::Dictionary>(dictionary.clone(), 6, 5);
}

inline bool detect_work_tag(const cv::Mat& image, const cv::Ptr<cv::aruco::Dictionary>& dictionary,
                            const cv::Ptr<cv::aruco::DetectorParameters>& detector, int id,
                            std::vector<cv::Point2f>& result, double min_edge_px = 20.) {
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(image, dictionary, corners, ids, detector);
  const auto match = std::find(ids.begin(), ids.end(), id);
  if (match == ids.end() || std::find(std::next(match), ids.end(), id) != ids.end()) return false;
  const auto& pixels = corners[std::distance(ids.begin(), match)];
  for (size_t i = 0; i < 4; ++i) {
    if (cv::norm(pixels[i] - pixels[(i + 1) % 4]) < min_edge_px) return false;
  }
  result = pixels;
  return true;
}

inline std::vector<cv::Point2f> detect_work_tag_fast(
    const cv::Mat& eye, const cv::Ptr<cv::aruco::Dictionary>& dict,
    const cv::Ptr<cv::aruco::DetectorParameters>& parameters, int id) {
  cv::Mat half;
  cv::pyrDown(eye, half);
  std::vector<cv::Point2f> candidate;
  if (!camera_vio::detect_work_tag(half, dict, parameters, id, candidate, 10.))
      return {};
  for (auto& point : candidate) {
      point *= 2.F;
      if (point.x < 6 || point.y < 6 || point.x >= eye.cols-6 || point.y >= eye.rows-6)
          return {};
  }
  const std::vector<cv::Point2f> seed = candidate;
  cv::cornerSubPix(eye, candidate, {4,4}, {-1,-1},
                   {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 15, 0.05});
  for (std::size_t i = 0; i < candidate.size(); ++i) {
      if (!std::isfinite(candidate[i].x) || !std::isfinite(candidate[i].y) ||
          cv::norm(candidate[i]-seed[i]) > 5. ||
          cv::norm(candidate[i]-candidate[(i+1)%candidate.size()]) < 20.)
          return {};
  }
  return candidate;
}

}  // namespace camera_vio
