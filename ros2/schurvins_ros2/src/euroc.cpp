#include <schurvins/session.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
using Clock = std::chrono::steady_clock;
namespace fs = std::filesystem;
static double ms(Clock::time_point a, Clock::time_point b) {
  return std::chrono::duration<double,std::milli>(b-a).count();
}
int main(int argc,char**argv) {
  if(argc!=5) return 2;
  cv::setNumThreads(1);
  const fs::path root=argv[3], out=argv[4];
  schurvins::Session session(argv[1],argv[2],out.string());
  std::ifstream left(root/"cam0/data.csv"),right(root/"cam1/data.csv"),imu(root/"imu0/data.csv");
  std::ofstream metrics(out/"frames.csv");
  if(!left || !right || !imu || !metrics) throw std::runtime_error("cannot open input or output");
  metrics<<"stamp_ns,core_ms,total_ms,pose,x,y,z,qx,qy,qz,qw\n"<<std::setprecision(17);
  std::string l,r,line; std::getline(left,l); std::getline(right,r); std::getline(imu,line);
  while(std::getline(left,l)) {
    const auto start=Clock::now();
    if(!std::getline(right,r) || l!=r) throw std::runtime_error("stereo index mismatch");
    const auto split=l.find(','); const auto t=std::stoll(l.substr(0,split));
    auto file=l.substr(split+1);if(!file.empty() && file.back()=='\r')file.pop_back();
    while(!session.covered(t)){
      if(!std::getline(imu,line))throw std::runtime_error("IMU coverage exhausted");
      std::replace(line.begin(),line.end(),',',' ');
      std::istringstream row(line);int64_t ti; std::array<double,3>w,a;
      if(!(row>>ti>>w[0]>>w[1]>>w[2]>>a[0]>>a[1]>>a[2]))throw std::runtime_error("invalid IMU row");
      session.imu(ti,w,a);
    }
    std::array<cv::Mat,2> pair;
    for(int i=0;i<2;++i)pair[i]=cv::imread((root/("cam"+std::to_string(i))/"data"/file).string(),cv::IMREAD_GRAYSCALE);
    const auto ready=Clock::now();auto p=session.stereo(t,std::move(pair));const auto end=Clock::now();
    metrics<<t<<','<<ms(ready,end)<<','<<ms(start,end)<<','<<bool(p);
    if(p){for(double x:p->xyz)metrics<<','<<x;for(double x:p->xyzw)metrics<<','<<x;}
    metrics<<'\n';
  }
  if(std::getline(right,r))throw std::runtime_error("extra right frames");
}
