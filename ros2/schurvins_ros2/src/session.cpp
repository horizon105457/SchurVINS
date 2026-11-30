#include <schurvins/session.hpp>
#include <svo_ros/svo_factory.h>
#include <svo/frame_handler_stereo.h>
#include <svo/imu_handler.h>
#include <svo/common/frame.h>
#include <svo/preview_matches.h>
#include <algorithm>
#include <filesystem>
#include <cmath>
namespace schurvins {
struct Session::Impl {
  std::shared_ptr<svo::FrameHandlerStereo> vio;
  std::shared_ptr<svo::ImuHandler> inertial;
  int64_t first=-1, latest=-1, last_image=-1, delay=0;
};
Session::Session(const std::string& config,const std::string& calibration,const std::string& trace)
    : impl_(std::make_unique<Impl>()) {
  auto cfg=YAML::LoadFile(config);
  if (!cfg["use_imu"].as<bool>()) throw std::invalid_argument("stereo IMU configuration required");
  std::filesystem::create_directories(trace);
  cfg["use_threaded_depthfilter"]=false;
  cfg["use_async_reprojectors"]=false;
  cfg["calib_file"]=calibration;
  cfg["trace_dir"]=trace;
  impl_->vio=svo::factory::makeStereo(cfg);
  impl_->inertial=svo::factory::getImuHandler(cfg);
  const double delay=impl_->inertial->imu_calib_.delay_imu_cam;
  if (!std::isfinite(delay) || std::abs(delay)>=1 || impl_->vio->getNCamera()->numCameras()!=2)
    throw std::invalid_argument("invalid stereo calibration or IMU delay");
  impl_->delay=std::llround(delay*1e9);
  impl_->vio->setImuHandler(impl_->inertial);
  impl_->vio->start();
}
Session::~Session()=default;
const vk::cameras::NCamera& Session::rig() const { return *impl_->vio->getNCamera(); }
size_t Session::visualUpdateEdges() const { return impl_->vio->visualUpdateEdges(); }
void Session::imu(int64_t ns,const std::array<double,3>& gyro,const std::array<double,3>& accel) {
  auto& s=*impl_;
  if(ns<=s.latest) throw std::invalid_argument("non-increasing IMU timestamp");
  s.inertial->addImuMeasurement(svo::ImuMeasurement(ns*1e-9,Eigen::Map<const Eigen::Vector3d>(gyro.data()),Eigen::Map<const Eigen::Vector3d>(accel.data())));
  if(s.first<0) s.first=ns;
  s.latest=ns;
}
bool Session::covered(int64_t ns) const {
  const auto t=ns-impl_->delay;
  return impl_->first>=0 && impl_->first<=t && t<=impl_->latest;
}
std::optional<Pose> Session::stereo(int64_t ns,std::array<cv::Mat,2>&& eyes) {
  auto& s=*impl_;
  if(ns<=s.last_image || !covered(ns)) throw std::invalid_argument("stereo time or IMU coverage");
  for(size_t i=0;i<2;++i){
    const auto& cam=s.vio->getNCamera()->getCamera(i);
    if(eyes[i].type()!=CV_8UC1 || eyes[i].cols!=cam.imageWidth() || eyes[i].rows!=cam.imageHeight())
      throw std::invalid_argument("image does not match stereo calibration");
  }
  s.last_image=ns;
  svo::Quaternion prior;
  if(!s.vio->hasStarted()){
    if(!s.inertial->getInitialAttitude(ns*1e-9,prior)) return {};
    s.vio->setRotationPrior(prior);
  }else if(auto last=s.vio->getLastFrames()){
    if(s.inertial->getRelativeRotationPrior(last->getMinTimestampNanoseconds()*1e-9,ns*1e-9,false,prior))
      s.vio->setRotationIncrementPrior(prior);
  }
  if (svo::preview_matches) {
    if (auto previous=s.vio->getLastFrames()) {
      for (size_t i=0;i<2;++i) {
        const auto& eye=previous->at(i);
        auto& snapshot=(*svo::preview_matches)[i];
        for (size_t j=0;j<eye->num_features_ && snapshot.previous_count<snapshot.previous.size();++j) {
          const int id=eye->track_id_vec_(j);
          if(id>=0) snapshot.previous[snapshot.previous_count++]={id,{float(eye->px_vec_(0,j)),float(eye->px_vec_(1,j))}};
        }
        std::sort(snapshot.previous.begin(),snapshot.previous.begin()+snapshot.previous_count,
                         [](const auto& a,const auto& b){return a.first<b.first;});
      }
    }
  }
  std::vector<cv::Mat> planes;
  planes.reserve(2);
  for(auto& eye:eyes) planes.emplace_back(std::move(eye));
  if(!s.vio->addOwnedImageBundle(std::move(planes),ns)) return {};
  auto frames=s.vio->getLastFrames();
  if(!frames || frames->getMinTimestampNanoseconds()!=ns || s.vio->stage()!=svo::Stage::kTracking) return {};
  const auto transform=frames->get_T_W_B();
  const auto p=transform.getPosition();
  const auto q=transform.getRotation().toImplementation();
  if(!p.allFinite() || !q.coeffs().allFinite()) throw std::runtime_error("nonfinite pose");
  return Pose{{p.x(),p.y(),p.z()},{q.x(),q.y(),q.z(),q.w()}};
}
}
