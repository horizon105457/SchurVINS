#include <vikit/cameras/equidistant_distortion.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  for (const auto& eye : YAML::LoadFile(argv[1])["cameras"].as<std::vector<YAML::Node>>()) {
    const auto camera = eye["camera"];
    const auto lens = camera["distortion"];
    const auto intrinsics = camera["intrinsics"]["data"].as<std::vector<double>>();
    const auto coefficients = lens["parameters"]["data"].as<std::vector<double>>();
    Eigen::VectorXd k = Eigen::Map<const Eigen::VectorXd>(coefficients.data(), coefficients.size());
    vk::cameras::EquidistantDistortion model(k, lens["bracket_inverse"].as<bool>(false));
    auto error = [&](double x, double y) {
      double u = x, v = y;
      model.undistort(u, v);
      model.distort(u, v);
      return std::hypot((u-x)*intrinsics[0], (v-y)*intrinsics[1]);
    };
    if (error(0, 0) != 0.0) return 1;
    double maximum = 0.0;
    int width = camera["image_width"].as<int>(), height = camera["image_height"].as<int>();
    for (int row = 0; row < height; ++row) {
      for (int col = 0; col < width; ++col) {
        double e = error((col-intrinsics[2])/intrinsics[0], (row-intrinsics[3])/intrinsics[1]);
        if (!std::isfinite(e)) return 1;
        maximum = std::max(maximum, e);
      }
    }
    std::cout << camera["label"].as<std::string>() << " max_roundtrip_px=" << maximum << '\n';
    if (maximum > 1e-6) return 1;
  }
}
