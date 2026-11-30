#include <hexbot_vio/tag_initialization.hpp>
#include <camera_vio/tag_detection.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opencv2/imgproc.hpp>
#include <vikit/cameras/camera_geometry_base.h>
#include <thread>

using Pose=Eigen::Isometry3d;
using namespace std::chrono_literals;
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  auto rig=vk::cameras::NCamera::loadFromYaml(argv[1]);
  rclcpp::NodeOptions options;
  options.append_parameter_override("tag_id",0);
  options.append_parameter_override("tag_size_m",.2);
  auto node=std::make_shared<rclcpp::Node>("anchor_test",options);
  hexbot_vio::TagInitialization anchor(*node,*rig);
  int published=0;
  geometry_msgs::msg::PoseStamped last;
  auto sub=node->create_subscription<geometry_msgs::msg::PoseStamped>("/vio/tag_pose",10,
    [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg){++published; last=*msg;});
  Pose odom_left=Pose::Identity();
  odom_left.linear()<<0,0,1,-1,0,0,0,-1,0;
  Pose odom_tag=Pose::Identity();
  odom_tag.linear()=Eigen::AngleAxisd(.25,Eigen::Vector3d::UnitZ()).toRotationMatrix()*
                   odom_left.linear()*Eigen::AngleAxisd(M_PI,Eigen::Vector3d::UnitX()).toRotationMatrix();
  odom_tag.translation()<<.38,0,0;
  const Pose left_body(rig->get_T_C_B(0).getTransformationMatrix());
  auto dictionary=camera_vio::tag_dictionary("36h12");
  auto tick=[&](int i,int id,bool healthy){
    Pose body=odom_left*left_body;
    body.translation().y()+=.075*std::sin(.13*i);
    cv::Mat images[2];
    for(int c=0;c<2;++c){
      images[c]=cv::Mat(400,640,CV_8U,cv::Scalar(255));
      if(id<0)continue;
      Pose camera_tag=Pose(rig->get_T_C_B(c).getTransformationMatrix())*body.inverse()*odom_tag;
      std::vector<cv::Point2f> target;
      for(auto xy:std::vector<cv::Point2d>{{-.1,.1},{.1,.1},{.1,-.1},{-.1,-.1}}){
        Eigen::Vector2d uv;
        rig->getCamera(c).project3(camera_tag*Eigen::Vector3d(xy.x,xy.y,0),&uv);
        target.emplace_back(uv.x(),uv.y());
      }
      cv::Mat marker;
      cv::aruco::drawMarker(dictionary,id,160,marker);
      std::vector<cv::Point2f> src{{0,0},{159,0},{159,159},{0,159}};
      cv::warpPerspective(marker,images[c],cv::getPerspectiveTransform(src,target),
                          images[c].size(),cv::INTER_NEAREST,cv::BORDER_CONSTANT,cv::Scalar(255));
    }
    anchor.process(images[0],images[1],rclcpp::Time(int64_t(i+1)*33333333),body,healthy);
    rclcpp::spin_some(node);std::this_thread::sleep_for(12ms);
    return body;
  };
  for(int i=0;i<60;++i)tick(i,i<20?0:(i<40?-1:1),i>=20);
  if(published) return 2;
  for(int i=60;i<220;++i)tick(i,0,true);
  if(!published)return 3;
  int before=published;
  Pose final;
  for(int i=220;i<250;++i)final=tick(i,-1,true);
  rclcpp::spin_some(node);
  if(published-before<28 || last.header.frame_id!="map")return 4;
  Eigen::Vector3d x=odom_tag.linear().col(2);x.z()=0;x.normalize();
  Pose odom_map=Pose::Identity();odom_map.linear().col(0)=x;
  odom_map.linear().col(1)=Eigen::Vector3d::UnitZ().cross(x);odom_map.translation()=odom_tag.translation();
  Pose expected=odom_map.inverse()*final;
  auto p=last.pose.position;auto q=last.pose.orientation;
  double error=(expected.translation()-Eigen::Vector3d(p.x,p.y,p.z)).norm();
  double angle=Eigen::Quaterniond(expected.linear()).angularDistance(Eigen::Quaterniond(q.w,q.x,q.y,q.z));
  std::cout<<"map position error m="<<error<<" rotation error rad="<<angle<<" poses after occlusion="<<published-before<<std::endl;
  anchor.reset();before=published;
  for(int i=250;i<275;++i)tick(i,-1,true);
  return error<.025 && angle<.06 && published==before ? 0:5;
}
