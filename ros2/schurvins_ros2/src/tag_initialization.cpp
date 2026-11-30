#include <hexbot_vio/tag_initialization.hpp>

#include <algorithm>
#include <future>
#include <sched.h>
#include <camera_vio/tag_detection.hpp>
#include <array>
#include <cmath>
#include <deque>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <vikit/cameras/camera_geometry_base.h>

namespace hexbot_vio {
namespace {
using Pose = Eigen::Isometry3d;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Pixels = std::vector<cv::Point2f>;

constexpr double radians = 0.017453292519943295;
constexpr double chi95 = 12.591587;  // Six-dimensional Gaussian confidence ellipsoid.
constexpr double maximum_rmse_px = 2.0;
constexpr int64_t observation_period_ns = 200'000'000;
constexpr int64_t window_ns = 4'000'000'000;
constexpr size_t max_views = 8;

struct View {
  int64_t stamp;
  Pose odom_body;
  std::array<Pixels, 2> pixels;
};

struct Fit {
  Pose tag_odom;
  double cost;
};

bool positive(double x) { return std::isfinite(x) && x > 0.0; }

Pose perturb(const Pose& reference, const cv::Mat& x) {
  Pose pose = reference;
  pose.translation() += Eigen::Vector3d(x.at<double>(0), x.at<double>(1), x.at<double>(2));
  const Eigen::Vector3d w(x.at<double>(3), x.at<double>(4), x.at<double>(5));
  const double angle = w.norm();
  if (angle > 0.) pose.linear() = Eigen::AngleAxisd(angle, w / angle).toRotationMatrix() * reference.linear();
  return pose;
}

double angular_distance(const Pose& a, const Pose& b) {
  return Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle();
}

void write_pose(const Pose& pose, geometry_msgs::msg::Pose& msg) {
  msg.position.x = pose.translation().x();
  msg.position.y = pose.translation().y();
  msg.position.z = pose.translation().z();
  const Eigen::Quaterniond q(pose.linear());
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.orientation.w = q.w();
}

class Reprojection final : public cv::LMSolver::Callback {
 public:
  Reprojection(const vk::cameras::NCamera& rig, const std::array<Pose, 2>& camera_body,
               const std::vector<cv::Point3d>& corners, const std::deque<View>& views,
               const Pose& reference)
      : rig_(rig), camera_body_(camera_body), corners_(corners), views_(views), reference_(reference) {}

  bool compute(cv::InputArray input, cv::OutputArray error, cv::OutputArray jacobian) const override {
    const cv::Mat x = input.getMat();
    cv::Mat residual;
    if (!evaluate(perturb(reference_, x), residual)) return false;
    residual.copyTo(error);
    if (!jacobian.needed()) return true;
    jacobian.create(residual.rows, 6, CV_64F);
    auto derivative = jacobian.getMat();
    for (int axis = 0; axis < 6; ++axis) {
      constexpr double h = 1e-6;
      cv::Mat shifted = x.clone(), upper, lower;
      shifted.at<double>(axis) += h;
      if (!evaluate(perturb(reference_, shifted), upper)) return false;
      shifted.at<double>(axis) -= 2 * h;
      if (!evaluate(perturb(reference_, shifted), lower)) return false;
      cv::Mat column = (upper - lower) / (2 * h);
      column.copyTo(derivative.col(axis));
    }
    return true;
  }

 private:
  bool evaluate(const Pose& tag_odom, cv::Mat& residual) const {
    residual.create(static_cast<int>(16 * views_.size()), 1, CV_64F);
    int row = 0;
    for (const auto& view : views_) {
      const Pose body_tag = (tag_odom * view.odom_body).inverse();
      for (size_t camera = 0; camera < 2; ++camera) {
        const Pose camera_tag = camera_body_[camera] * body_tag;
        for (size_t i = 0; i < corners_.size(); ++i) {
          const auto& c = corners_[i];
          const Eigen::Vector3d point = camera_tag * Eigen::Vector3d(c.x, c.y, c.z);
          if (!point.allFinite() || point.z() <= 1e-4) return false;
          Eigen::Vector2d uv;
          rig_.getCamera(camera).project3(point, &uv);
          if (!uv.allFinite()) return false;
          residual.at<double>(row++) = uv.x() - view.pixels[camera][i].x;
          residual.at<double>(row++) = uv.y() - view.pixels[camera][i].y;
        }
      }
    }
    return true;
  }

  const vk::cameras::NCamera& rig_;
  const std::array<Pose, 2>& camera_body_;
  const std::vector<cv::Point3d>& corners_;
  const std::deque<View>& views_;
  Pose reference_;
};
}  // namespace

class TagInitialization::Impl {
 public:
  Impl(rclcpp::Node& node, const vk::cameras::NCamera& rig) : node_(node), rig_(rig) {
    id_ = node.declare_parameter<int>("tag_id", -1);
    if (id_ == -1) return;
    diagnostic_dir_=node.declare_parameter<std::string>("tag_diagnostic_dir","");
    const double size = node.declare_parameter<double>("tag_size_m", 0.);
    frame_ = node.declare_parameter<std::string>("tag_frame", "map");
    position_tolerance_ = node.declare_parameter<double>("tag_position_tolerance_m", 0.06);
    rotation_tolerance_ = radians * node.declare_parameter<double>("tag_angle_tolerance_deg", 5.);
    pixel_sigma_ = node.declare_parameter<double>("tag_pixel_sigma_px", 1.);
    position_floor_ = node.declare_parameter<double>("tag_position_floor_m", .01);
    rotation_floor_ = radians * node.declare_parameter<double>("tag_angle_floor_deg", .5);
    if (id_ < 0 || id_ >= 250 || !positive(size) || !positive(position_tolerance_) ||
        !positive(rotation_tolerance_) || !positive(pixel_sigma_) || !positive(position_floor_) ||
        !positive(rotation_floor_) || frame_.empty() || frame_.front() == '/' || frame_ == "vio_world")
      throw std::invalid_argument("Invalid single-Tag initialization parameters (MIP 36h12)");
    const double half = size / 2.;
    corners_ = {{-half, half, 0.}, {half, half, 0.}, {half, -half, 0.}, {-half, -half, 0.}};
    for (size_t c = 0; c < 2; ++c) camera_body_[c] = Pose(rig_.get_T_C_B(c).getTransformationMatrix());
    dictionary_ = camera_vio::tag_dictionary(node.declare_parameter<std::string>("tag_family","36h12"));
    detector_ = cv::aruco::DetectorParameters::create();
    detector_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    pose_pub_ = node.create_publisher<geometry_msgs::msg::PoseStamped>("/vio/tag_pose", rclcpp::QoS(1).reliable());
    status_pub_ = node.create_publisher<std_msgs::msg::String>("/vio/tag_status", rclcpp::QoS(1).transient_local());
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node);
    state("waiting_for_visual_tracking");
  }

  void reset() {
    if (id_ < 0) return;
    if (worker_.valid()) worker_.get();
    if (check_.valid()) check_.get();
    last_check_=-1;
    conflicting_=0; attempts_=0;
    views_.clear();
    committed_.reset();
    healthy_frames_ = confirmations_ = 0;
    stale_ = false;
    last_attempt_ = -1;
    state("waiting_for_visual_tracking");
  }

  void process(const cv::Mat& left, const cv::Mat& right, const rclcpp::Time& stamp,
               const Pose& odom_body, bool healthy) {
    if (id_ < 0) return;
    healthy_frames_ = healthy ? std::min(healthy_frames_ + 1, 5) : 0;
    if (worker_.valid()) {
      if (!healthy) stale_ = true;
      if (worker_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
      worker_.get();
      if (stale_) { committed_.reset(); confirmations_ = 0; views_.clear(); stale_ = false; }
    }
    if (!committed_) {
      if (healthy_frames_ < 5) {
        views_.clear(); confirmations_ = 0; state("waiting_for_visual_tracking"); return;
      }
      if (last_attempt_ >= 0 && stamp.nanoseconds() - last_attempt_ < observation_period_ns) return;
      last_attempt_ = stamp.nanoseconds();
      worker_ = std::async(std::launch::async, [this,left,right,stamp,odom_body] {
        pin_worker();
        try { observe({left,right},stamp,odom_body); }
        catch (const cv::Exception& e) { confirmations_=0; views_.clear(); state("pose_fit_rejected"); }
      });
      return;
    }
    if (!healthy && left.empty()) return;
    if (check_.valid() && check_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      const auto error=check_.get();
      if (!std::isnan(error)) conflicting_=error>2*maximum_rmse_px ? std::min(conflicting_+1,2) : 0;
    }
    state(conflicting_>=2 ? "anchor_inconsistent" : "ready");
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_;
    write_pose(*committed_ * odom_body, msg.pose);
    pose_pub_->publish(msg);
    geometry_msgs::msg::TransformStamped tf;
    tf.header = msg.header;
    tf.child_frame_id = "vio_world";
    tf.transform.translation.x = committed_->translation().x();
    tf.transform.translation.y = committed_->translation().y();
    tf.transform.translation.z = committed_->translation().z();
    const Eigen::Quaterniond q(committed_->linear());
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    tf_->sendTransform(tf);
    tf.header.frame_id = "vio_world";
    tf.child_frame_id = "camera_imu_frame";
    geometry_msgs::msg::Pose body;
    write_pose(odom_body,body);
    tf.transform.translation.x=body.position.x;
    tf.transform.translation.y=body.position.y;
    tf.transform.translation.z=body.position.z;
    tf.transform.rotation=body.orientation;
    tf_->sendTransform(tf);
    if (healthy && stamp.nanoseconds()-last_check_ >= 1000000000LL &&
        !check_.valid()) {
      last_check_=stamp.nanoseconds();
      check_=std::async(std::launch::async,[this,left,right,stamp,odom_body] {
        pin_worker();
        View view{stamp.nanoseconds(),odom_body,{}};
        if (!detect(left,view.pixels[0]) || !detect(right,view.pixels[1])) return std::numeric_limits<double>::quiet_NaN();
        std::deque<View> views{view};
        Reprojection residual(rig_,camera_body_,corners_,views,candidate_);
        cv::Mat errors;
        if (!residual.compute(cv::Mat::zeros(6,1,CV_64F),errors,cv::noArray()))
          return std::numeric_limits<double>::infinity();
        const double error=cv::norm(errors)/std::sqrt(8.);
        RCLCPP_INFO(node_.get_logger(),"Tag revisit reprojection RMS %.3f px",error);
        return error;
      });
    }
  }

 private:
  static void pin_worker() {
    cpu_set_t mask; CPU_ZERO(&mask);
    for (int cpu=0; cpu<4; ++cpu) CPU_SET(cpu,&mask);
    if (sched_setaffinity(0,sizeof(mask),&mask)) throw std::runtime_error("Tag worker affinity");
  }
  void state(const std::string& value) {
    if (value != "confirming_tag" && value != "ready") confirmations_ = 0;
    if (state_ == value) return;
    state_ = value;
    RCLCPP_INFO(node_.get_logger(),"Tag anchor: %s",value.c_str());
    std_msgs::msg::String msg;
    msg.data = value;
    status_pub_->publish(msg);
  }

  bool detect(const cv::Mat& image, Pixels& result) const {
    result = camera_vio::detect_work_tag_fast(image,dictionary_,detector_,id_);
    return !result.empty();
  }

  std::vector<Pose> seeds(const View& view) const {
    std::vector<cv::Point2d> normalized;
    for (const auto& px : view.pixels[0]) {
      Eigen::Vector3d ray;
      if (!rig_.getCamera(0).backProject3(Eigen::Vector2d(px.x, px.y), &ray) || !ray.allFinite() ||
          ray.z() <= 0.) return {};
      normalized.emplace_back(ray.x() / ray.z(), ray.y() / ray.z());
    }
    std::vector<cv::Mat> rotation, translation;
    cv::solvePnPGeneric(corners_, normalized, cv::Matx33d::eye(), cv::noArray(),
                        rotation, translation, false, cv::SOLVEPNP_IPPE_SQUARE);
    std::vector<Pose> starts;
    for (size_t i = 0; i < rotation.size(); ++i) {
      cv::Mat tangent = cv::Mat::zeros(6, 1, CV_64F);
      translation[i].copyTo(tangent.rowRange(0, 3));
      rotation[i].copyTo(tangent.rowRange(3, 6));
      if (cv::checkRange(tangent)) {
        const Pose camera_tag = perturb(Pose::Identity(), tangent);
        starts.emplace_back((view.odom_body * camera_body_[0].inverse() * camera_tag).inverse());
      }
    }
    return starts;
  }

  void observe(const std::array<cv::Mat, 2>& images, const rclcpp::Time& stamp, const Pose& odom_body) {
    while (!views_.empty() && stamp.nanoseconds() - views_.front().stamp > window_ns) views_.pop_front();
    View view{stamp.nanoseconds(), odom_body, {}};
    const bool left_found=detect(images[0],view.pixels[0]);
    const bool right_found=detect(images[1],view.pixels[1]);
    if (++attempts_==2 && !diagnostic_dir_.empty()) {
      cv::Mat pair;
      cv::hconcat(images[0],images[1],pair);
      cv::imwrite(diagnostic_dir_+"/tag-stereo.png",pair);
      RCLCPP_INFO(node_.get_logger(),"Tag input snapshot stamp=%ld left=%d right=%d",
                  static_cast<long>(stamp.nanoseconds()),left_found,right_found);
    }
    if (!left_found || !right_found) {
      confirmations_=0; views_.clear(); state("waiting_for_tag");
      return;
    }

    // Near-identical geometries share corner bias and must not tighten the confidence gate.
    // Repeated stationary views confirm consistency but do not add independent information.
    const auto duplicate=std::find_if(views_.begin(),views_.end(),[&](const View& prior) {
      return (prior.odom_body.translation()-view.odom_body.translation()).norm()<.035 &&
             angular_distance(prior.odom_body,view.odom_body)<4*radians;
    });
    auto starts = seeds(view);
    if (starts.empty()) {
      state("pose_fit_rejected");
      return;
    }
    auto window = views_;
    if (duplicate!=views_.end()) window.erase(window.begin()+std::distance(views_.begin(),duplicate));
    window.push_back(std::move(view));
    if (window.size() > max_views) window.pop_front();

    std::vector<Fit> candidates;
    for (const auto& start : starts) {
      auto residual = cv::makePtr<Reprojection>(rig_, camera_body_, corners_, window, start);
      cv::Mat x = cv::Mat::zeros(6, 1, CV_64F), before, after;
      if (!residual->compute(x, before, cv::noArray())) continue;
      cv::LMSolver::create(residual, 18)->run(x);
      if (!cv::checkRange(x) || !residual->compute(x, after, cv::noArray())) continue;
      bool valid = true;
      for (int row = 0; row < after.rows; row += 16) {
        if (cv::norm(after.rowRange(row, row + 16), cv::NORM_L2SQR) > 8 * maximum_rmse_px * maximum_rmse_px)
          valid = false;
      }
      if (valid) candidates.push_back({perturb(start, x), cv::norm(after, cv::NORM_L2SQR)});
    }
    if (candidates.empty()) {
      state("pose_fit_rejected");
      return;
    }
    if (duplicate==views_.end()) views_=window;
    std::sort(candidates.begin(), candidates.end(), [](const Fit& a, const Fit& b) { return a.cost < b.cost; });
    const auto& best = candidates.front();
    for (const auto& alternative : candidates) {
      if (alternative.cost - best.cost < 9 * pixel_sigma_ * pixel_sigma_ &&
          ((alternative.tag_odom.translation() - best.tag_odom.translation()).norm() > position_tolerance_ / 2 ||
           angular_distance(alternative.tag_odom, best.tag_odom) > rotation_tolerance_ / 2)) {
        state("ambiguous_pose");
        return;
      }
    }

    Reprojection objective(rig_, camera_body_, corners_, window, best.tag_odom);
    cv::Mat error, jacobian;
    if (!objective.compute(cv::Mat::zeros(6, 1, CV_64F), error, jacobian)) return;
    Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor>> j(
        jacobian.ptr<double>(), jacobian.rows, 6);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(j, Eigen::ComputeThinV);
    if (svd.singularValues()(5) <= svd.singularValues()(0) * 1e-8) {
      state("insufficient_information");
      return;
    }
    Matrix6 covariance = svd.matrixV() *
        (pixel_sigma_ * pixel_sigma_ * svd.singularValues().array().square().inverse()).matrix().asDiagonal() *
        svd.matrixV().transpose();
    // Check positional uncertainty at the body, not only at the VIO origin.
    const Eigen::Vector3d lever = best.tag_odom.linear() * odom_body.translation();
    Eigen::Matrix3d cross;
    cross << 0., -lever.z(), lever.y(), lever.z(), 0., -lever.x(), -lever.y(), lever.x(), 0.;
    Matrix6 body_jacobian = Matrix6::Identity();
    body_jacobian.topRightCorner<3, 3>() = -cross;
    covariance.diagonal().head<3>().array() += position_floor_ * position_floor_;
    covariance.diagonal().tail<3>().array() += rotation_floor_ * rotation_floor_;
    Vector6 scale;
    scale.head<3>().setConstant(1. / position_tolerance_);
    scale.tail<3>().setConstant(1. / rotation_tolerance_);
    const Matrix6 normalized = scale.asDiagonal() * body_jacobian * covariance *
        body_jacobian.transpose() * scale.asDiagonal();
    if (!normalized.allFinite()) {
      state("insufficient_information");
      return;
    }
    Eigen::SelfAdjointEigenSolver<Matrix6> eigenvalues(normalized, Eigen::EigenvaluesOnly);
    if (eigenvalues.info() != Eigen::Success) {
      state("insufficient_information");
      return;
    }
    const double bound = std::sqrt(chi95 * eigenvalues.eigenvalues().maxCoeff());
    RCLCPP_DEBUG(node_.get_logger(), "Tag %d: %zu distinct views, normalized 95%% bound %.3f",
                 id_, views_.size(), bound);
    if (!std::isfinite(bound) || bound > 1.) {
      RCLCPP_DEBUG(node_.get_logger(),"confidence gate bound=%.3f, distinct observations=%zu",bound,window.size());
      state("insufficient_information");
      return;
    }

    if (!confirmations_ || (candidate_.translation()-best.tag_odom.translation()).norm()>position_tolerance_ ||
        angular_distance(candidate_,best.tag_odom)>rotation_tolerance_) confirmations_=0;
    candidate_=best.tag_odom;
    if (++confirmations_<3) { state("confirming_tag"); return; }
    // Map origin is the fixed tag center; +Z follows odom gravity and +X
    // follows the horizontal projection of the tag front normal.
    const Pose odom_tag = best.tag_odom.inverse();
    Eigen::Vector3d x=odom_tag.linear().col(2); x.z()=0;
    if (x.norm()<0.25) { confirmations_=0; state("tag_normal_near_vertical"); return; }
    x.normalize();
    Pose odom_map=Pose::Identity();
    odom_map.linear().col(0)=x;
    odom_map.linear().col(1)=Eigen::Vector3d::UnitZ().cross(x);
    odom_map.translation()=odom_tag.translation();
    committed_=odom_map.inverse();
    views_.clear();
  }

  rclcpp::Node& node_;
  const vk::cameras::NCamera& rig_;
  Pose candidate_=Pose::Identity();
  int confirmations_=0, healthy_frames_=0;
  bool stale_=false;
  int id_;
  int64_t last_attempt_ = -1;
  double position_tolerance_, rotation_tolerance_, pixel_sigma_, position_floor_, rotation_floor_;
  std::string frame_, state_;
  std::vector<cv::Point3d> corners_;
  std::deque<View> views_;
  std::array<Pose, 2> camera_body_;
  std::optional<Pose> committed_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> detector_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  int64_t last_check_=-1;
  std::future<void> worker_;
  std::future<double> check_;
  std::string diagnostic_dir_;
  int attempts_=0,conflicting_=0;
};

TagInitialization::TagInitialization(rclcpp::Node& node, const vk::cameras::NCamera& cameras)
    : impl_(std::make_unique<Impl>(node, cameras)) {}
TagInitialization::~TagInitialization() = default;

void TagInitialization::process(const cv::Mat& left, const cv::Mat& right, const rclcpp::Time& stamp,
                                const Eigen::Isometry3d& odom_body, bool healthy) {
  impl_->process(left, right, stamp, odom_body, healthy);
}

void TagInitialization::reset() { impl_->reset(); }
}  // namespace hexbot_vio
