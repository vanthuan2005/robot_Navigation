#include <chrono>
#include <algorithm>
#include <array>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
using namespace std::chrono_literals;
class DepthHealth:public rclcpp::Node {
 public:
 DepthHealth():Node("rn_depth_health"){
  max_age_=declare_parameter("max_age_s",.30);
  if(max_age_<=0||max_age_>.30)throw std::invalid_argument("Depth deadline cannot exceed 300 ms");
  auto image=declare_parameter<std::string>("image_topic","/camera/camera/depth/image_rect_raw");
  auto info=declare_parameter<std::string>("info_topic","/camera/camera/depth/camera_info");
  output_=create_publisher<std_msgs::msg::String>("/camera/readiness",1);
  image_=create_subscription<sensor_msgs::msg::Image>(image,rclcpp::SensorDataQoS().keep_last(1),[this](sensor_msgs::msg::Image::ConstSharedPtr m){
   if(m->width&&m->height&&m->step>=m->width*2&&m->data.size()>=size_t(m->step)*m->height&&
      (m->encoding=="16UC1"||m->encoding=="32FC1")&&!m->header.frame_id.empty())receive(0,m->header.stamp);
  });
  info_=create_subscription<sensor_msgs::msg::CameraInfo>(info,rclcpp::SensorDataQoS().keep_last(1),[this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){
   if(m->width&&m->height&&std::isfinite(m->k[0])&&std::isfinite(m->k[4])&&m->k[0]>0&&m->k[4]>0)receive(1,m->header.stamp);
  });
  timer_=create_wall_timer(50ms,[this]{publish();});
 }
 private:
 static int64_t steady(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
 void receive(size_t i,const builtin_interfaces::msg::Time &s){
  int64_t stamp=int64_t(s.sec)*1000000000LL+s.nanosec;double age=(now().nanoseconds()-stamp)*1e-9;
  if(stamp>stamps_[i]&&age>=-.05&&age<max_age_){stamps_[i]=stamp;receipts_[i]=steady();}
 }
 void publish(){
  int64_t ros=now().nanoseconds(),mono=steady(),oldest=0;bool ready=true;
  for(size_t i=0;i<2;++i){
   int64_t age=std::max<int64_t>({0,ros-stamps_[i],mono-receipts_[i]});oldest=std::max(oldest,age);
   ready=ready&&stamps_[i]>0&&age<max_age_*1e9&&ros-stamps_[i]>=-50000000LL;
  }
  std_msgs::msg::String m;m.data="{\"stamp_ns\":"+std::to_string(ros)+",\"oldest_age_ns\":"+std::to_string(oldest)+",\"ready\":"+(ready?"true":"false")+"}";output_->publish(m);
 }
 double max_age_;std::array<int64_t,2> stamps_{},receipts_{};
 rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_;
 rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr output_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char **argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<DepthHealth>());rclcpp::shutdown();}
