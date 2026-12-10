#include <chrono>
#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "rn_odometry/encoder_core.hpp"
#include "rn_odometry/clock_continuity.hpp"
using json=nlohmann::json;
using namespace std::chrono_literals;
using rn_odometry::EncoderCore;
using rn_odometry::Parameters;
using rn_odometry::Wheel;
using rn_odometry::Pose;
static double steady_now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
class EncoderOdometry:public rclcpp::Node {
 public:
  explicit EncoderOdometry(const rclcpp::NodeOptions &node_options=rclcpp::NodeOptions(),
                           std::function<void()> publication_hook={}):
      Node("encoder_odometry",node_options),publication_hook_(std::move(publication_hook)){
    Parameters p;
    p.radius=declare_parameter("wheel_radius_m",p.radius);p.track=declare_parameter("wheel_track_m",p.track);
    p.cpr=double(declare_parameter<int64_t>("counts_per_revolution",330));
    if(declare_parameter("use_gyro",false))throw std::invalid_argument("This package supports encoder-only odometry");
#define PARAM(name) p.name=declare_parameter(#name,p.name)
    PARAM(wheel_timeout);PARAM(max_interval);
    PARAM(max_wheel_speed);PARAM(max_yaw_rate);PARAM(stationary_duration);PARAM(velocity_window);
#undef PARAM
    core_=std::make_unique<EncoderCore>(p);
    base_=declare_parameter<std::string>("base_frame","base_footprint");odom_=declare_parameter<std::string>("odom_frame","odom");
    if(base_.empty()||odom_.empty()||base_==odom_)throw std::invalid_argument("Distinct frames required");
    geometry_=declare_parameter<int64_t>("geometry_id",0);max_age_=declare_parameter("max_input_age",.15);
    if(!std::isfinite(max_age_)||max_age_<=0)throw std::invalid_argument("Invalid max_input_age");
    input_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    publication_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    rclcpp::SubscriptionOptions options;options.callback_group=input_group_;
    wheel_sub_=create_subscription<std_msgs::msg::String>("/base/wheel_state_latest",rclcpp::SensorDataQoS().keep_last(16),
      [this](std_msgs::msg::String::ConstSharedPtr msg){wheel(*msg);},options);
    odom_pub_=create_publisher<nav_msgs::msg::Odometry>("/odometry/filtered",10);
    health_pub_=create_publisher<std_msgs::msg::Bool>("/base/odom_valid",1);
    status_pub_=create_publisher<std_msgs::msg::String>("/base/odometry/status",1);
    broadcaster_=std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    acknowledge_=create_service<std_srvs::srv::Trigger>("/base/odometry/acknowledge_gap",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response){acknowledge(*response);},
      rmw_qos_profile_services_default,input_group_);
    clock_.observe(now().nanoseconds(),steady_ns());
    input_timer_=create_wall_timer(20ms,[this](){tick();},input_group_);
    publication_timer_=create_wall_timer(20ms,[this](){publish();},publication_group_);
    RCLCPP_INFO(get_logger(),"Encoder-only odometry; dedicated input/publication executors");
  }
  json diagnostics(){std::lock_guard<std::mutex> lock(mutex_);return status();}
  rclcpp::CallbackGroup::SharedPtr input_group()const{return input_group_;}
  rclcpp::CallbackGroup::SharedPtr publication_group()const{return publication_group_;}
 private:
  std::function<void()> publication_hook_;
  std::unique_ptr<EncoderCore> core_;
  std::mutex mutex_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::CallbackGroup::SharedPtr input_group_,publication_group_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr wheel_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr health_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr acknowledge_;
  rclcpp::TimerBase::SharedPtr input_timer_,publication_timer_;
  std::string base_,odom_,output_fault_,output_error_,wheel_rejection_;
  const std::string odometry_session_=std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  bool publication_ready_=false,valid_=false;
  int64_t geometry_=0;
  rn_odometry::ClockContinuity clock_;
  size_t accepted_wheel_=0,rejected_wheel_=0;
  double max_age_=.15,completed_=0,last_status_=-INFINITY;
  double max_wheel_receipt_gap_=0,max_wheel_transport_age_=0;
  json first_fault_=nullptr;
  json wheel_pipeline_=json::object();
  double last_fusion_=0,last_pose_update_=0,last_wheel_callback_=0,last_fusion_interval_=0;
  double wheel_lock_wait_=0;
  std::atomic<int> publish_stage_{0};
  std::atomic<double> publish_stage_started_{0},publish_started_{0},publish_finished_{0};
  std::optional<double> stable_since_;
  std::map<std::string,size_t> rejection_codes_;
  static int64_t steady_ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  bool recent(double stamp)const{double age=this->now().seconds()-stamp;return std::isfinite(stamp)&&age>=-.02&&age<=max_age_;}
  static double stamp(const builtin_interfaces::msg::Time &t){return double(t.sec)+double(t.nanosec)*1e-9;}
  void stage(int value){publish_stage_started_.store(steady_now());publish_stage_.store(value);}
  json pipeline(double time)const{
    const double ros=this->now().seconds();
    const auto age=[&](double value)->json{return value>0?json(time-value):json(nullptr);};
    return {{"wheel_path",wheel_pipeline_},
      {"wheel_callback_age_s",age(last_wheel_callback_)},
      {"wheel_callback_lock_wait_s",wheel_lock_wait_},
      {"fusion_tick_age_s",age(last_fusion_)},{"pose_updated_age_s",age(last_pose_update_)},
      {"fusion_tick_interval_s",last_fusion_interval_},
      {"clock_ros_interval_s",clock_.ros_interval*1e-9},
      {"clock_steady_interval_s",clock_.steady_interval*1e-9},
      {"clock_delta_skew_s",clock_.skew*1e-9},
      {"pose_stamp_age_s",core_->last_output?json(ros-core_->last_output->stamp):json(nullptr)},
      {"wheel_stamp_age_s",core_->last_wire?json(ros-core_->last_wire->stamp):json(nullptr)},
      {"pending_wheels",core_->pending.size()},
      {"pending_oldest_stamp_age_s",core_->pending.empty()?json(nullptr):json(ros-core_->pending.front().stamp)},
      {"publish_stage",publish_stage_.load()},
      {"publish_stage_names",{"idle","snapshot","odom_dds","tf_dds","valid_dds","status_dds"}},
      {"publish_stage_age_s",age(publish_stage_started_.load())},
      {"publish_started_age_s",age(publish_started_.load())},
      {"publish_finished_age_s",age(publish_finished_.load())},
      {"publish_success_age_s",age(completed_)}};
  }
  void wheel(const std_msgs::msg::String &message){
    const double entered=steady_now();
    std::lock_guard<std::mutex> lock(mutex_);last_wheel_callback_=entered;wheel_lock_wait_=steady_now()-entered;std::string code="MALFORMED_SAMPLE";
    try{
      auto d=json::parse(message.data);
      wheel_pipeline_=json::object();
      wheel_pipeline_["uart_poll_trace"]=d.value("uart_poll_trace",json::object());
      wheel_pipeline_["callback_monotonic_s"]=entered;
      if(d.contains("sample_ros_ns")&&d["sample_ros_ns"].is_number_integer())
        wheel_pipeline_["source_stamp_age_at_callback_s"]=now().seconds()-d["sample_ros_ns"].get<int64_t>()*1e-9;
      const std::array<const char*,5> keys={"sample_monotonic_ns","uart_read_monotonic_ns","receipt_monotonic_ns","wheel_ipc_enqueue_monotonic_ns","wheel_worker_receive_monotonic_ns"};
      for(const auto key:keys)if(d.contains(key)&&d[key].is_number_integer()){
        wheel_pipeline_[key]=d[key];
        wheel_pipeline_[std::string("callback_age_from_")+key+"_s"]=entered-d[key].get<int64_t>()*1e-9;
      }
      wheel_pipeline_["boot_id"]=d.value("boot_id",int64_t(0));wheel_pipeline_["sequence"]=d.value("sequence",int64_t(0));
      auto integer=[&d](const char *key)->int64_t{const auto &v=d.at(key);if(!v.is_number_integer())throw std::runtime_error("Integer required");return v.get<int64_t>();};
      if(integer("geometry_id")!=geometry_){code="CONFIG_MISMATCH";throw std::runtime_error("Wheel geometry mismatch");}
      if(integer("flags")&4){code="ESP32_FAULT";throw std::runtime_error("ESP32 wheel fault");}
      Wheel sample;
      const int64_t boot=integer("boot_id"),sequence=integer("sequence"),uptime=integer("mcu_uptime_ms");
      if(boot<=0||boot>0xffffffffLL||sequence<0||sequence>0xffffffffLL||uptime<0||uptime>0xffffffffLL)throw std::runtime_error("Invalid MCU counters");
      sample.boot=uint32_t(boot);sample.sequence=uint32_t(sequence);sample.uptime=uint32_t(uptime);
      if(d.at("counts").size()!=2||d.at("target_rpm").size()!=2)throw std::runtime_error("Two wheel values required");
      for(size_t i=0;i<2;++i){
        if(!d.at("counts").at(i).is_number_integer())throw std::runtime_error("Integer encoder required");
        auto count=d.at("counts").at(i).get<int64_t>();
        if(count<INT32_MIN||count>INT32_MAX)throw std::runtime_error("Encoder counter out of range");
        sample.counts[i]=int32_t(count);sample.targets[i]=d.at("target_rpm").at(i).get<double>();
        if(!std::isfinite(sample.targets[i]))throw std::runtime_error("Invalid wheel target");
      }
      sample.stamp_ns=integer(d.contains("sample_ros_ns")?"sample_ros_ns":"receipt_ros_ns");
      if(d.contains("clock_model_version")){
        auto version=integer("clock_model_version");
        if(version!=1&&version!=2)throw std::runtime_error("Unsupported wheel clock model");
        sample.clock_model_version=unsigned(version);
      }
      sample.stamp=double(sample.stamp_ns)*1e-9;
      sample.receipt=steady_now();
      if(std::isfinite(core_->last_wheel_receipt))max_wheel_receipt_gap_=std::max(max_wheel_receipt_gap_,sample.receipt-core_->last_wheel_receipt);
      if(d.contains("receipt_monotonic_ns"))max_wheel_transport_age_=std::max(max_wheel_transport_age_,sample.receipt-double(integer("receipt_monotonic_ns"))*1e-9);
      if(!recent(sample.stamp)){
        code="STAMP_OUT_OF_RANGE";
        if(now().seconds()-sample.stamp>max_age_){++rejected_wheel_;++rejection_codes_[code];wheel_rejection_="Stale wheel timestamp";return;}
        throw std::runtime_error("Wheel timestamp out of range");
      }
      bool accepted=core_->wheel(sample);accepted_wheel_+=accepted;rejected_wheel_+=!accepted;
    }catch(const std::exception &error){++rejected_wheel_;++rejection_codes_[code];wheel_rejection_=error.what();core_->fail("wheel_input_invalid");}
  }
  void tick(){
    std::lock_guard<std::mutex> lock(mutex_);double time=steady_now();auto ros=now().nanoseconds();
    if(clock_.observe(ros,steady_ns()))core_->fail("ros_clock_jump");
    const auto old_stamp=core_->last_output?core_->last_output->stamp:-INFINITY;
    core_->drain(time);last_fusion_interval_=last_fusion_>0?steady_now()-last_fusion_:0;last_fusion_=steady_now();
    if(core_->last_output&&core_->last_output->stamp!=old_stamp)last_pose_update_=last_fusion_;
    bool tracking=core_->active&&core_->fault.empty()&&!core_->unknown_motion;
    bool fresh=core_->last_output&&recent(core_->last_output->stamp);
    bool published=completed_>0&&time-completed_<=max_age_;
    if(fresh&&published){if(!stable_since_)stable_since_=time;if(time-*stable_since_>=2.)publication_ready_=true;}
    else stable_since_.reset();
    if(!output_error_.empty())output_fault_="odometry_publisher_error";
    else if(publication_ready_&&(!fresh||!published)&&output_fault_.empty())output_fault_="odometry_publish_stale";
    valid_=tracking&&fresh&&published&&publication_ready_&&output_fault_.empty();
    if(first_fault_.is_null()&&(!core_->fault.empty()||!output_fault_.empty())){
      first_fault_={{"reason",core_->fault.empty()?output_fault_:core_->fault},
        {"ros_time_s",now().seconds()},{"wheel_receipt_age_s",time-core_->last_wheel_receipt},
        {"wheel_stamp_age_s",core_->last_wire?json(now().seconds()-core_->last_wire->stamp):json(nullptr)},
        {"accepted_wheel",accepted_wheel_},
        {"pipeline",pipeline(time)}};
    }
  }
  json status(){
    auto &c=*core_;double ros=now().seconds();
    std::string reason=!c.fault.empty()?c.fault:!output_fault_.empty()?output_fault_:
      c.active&&!valid_&&!c.unknown_motion?"waiting_for_publication":c.reason;
    return json{{"stamp_ns",now().nanoseconds()},{"odometry_session",odometry_session_},{"valid",valid_},{"tracking",c.active},{"source","wheel_only"},
      {"implementation","native_cpp"},{"reason",reason},{"fault",!c.fault.empty()?c.fault:output_fault_},
      {"executor_model","dedicated_input_publication"},
      {"unknown_motion",c.unknown_motion},{"epoch",c.epoch},{"geometry_id",geometry_},
      {"wheel_clock_model_version",c.last_wire?c.last_wire->clock_model_version:0},
      {"output_error",output_error_},{"publication_ready",publication_ready_},{"wheel_input","ros_topic_native"},
      {"first_fault",first_fault_},{"pipeline",pipeline(steady_now())},{"timing",{{"max_wheel_receipt_gap_s",max_wheel_receipt_gap_},
        {"max_wheel_transport_age_s",max_wheel_transport_age_}}},
      
      {"accepted",{{"wheel",accepted_wheel_}}},
      {"rejected",{{"wheel",rejected_wheel_}}},
      {"wheel_rejection_codes",rejection_codes_},{"last_wheel_rejection",wheel_rejection_},
      {"wheel_stamp_age_s",c.last_wire?json(ros-c.last_wire->stamp):json(nullptr)},
      {"stationary_seconds",c.last_wire&&c.still_since?json(c.last_wire->stamp-*c.still_since):json(nullptr)},
      {"pose",{{"x",c.x},{"y",c.y},{"yaw",c.yaw}}},
      {"wheel_yaw_rate",c.last_output?json(c.last_output->wheel_yaw_rate):json(nullptr)}};
  }
  void publish(){
    publish_started_.store(steady_now());stage(1);
    std::optional<Pose> sample;bool tracking=false,valid=false;std::string diagnostic;
    {
      std::lock_guard<std::mutex> lock(mutex_);sample=core_->last_output;tracking=core_->active&&core_->fault.empty()&&!core_->unknown_motion;valid=valid_;
      if(steady_now()-last_status_>=.2){last_status_=steady_now();diagnostic=status().dump();}
    }
    try{
      if(publication_hook_)publication_hook_();
      bool good=tracking&&sample&&recent(sample->stamp);
      if(good){
        nav_msgs::msg::Odometry message;message.header.stamp=rclcpp::Time(int64_t(std::llround(sample->stamp*1e9)));message.header.frame_id=odom_;message.child_frame_id=base_;
        message.pose.pose.position.x=sample->x;message.pose.pose.position.y=sample->y;
        message.pose.pose.orientation.z=std::sin(sample->yaw*.5);message.pose.pose.orientation.w=std::cos(sample->yaw*.5);
        message.twist.twist.linear.x=sample->v;message.twist.twist.angular.z=sample->w;
        for(size_t i=0;i<3;++i)message.pose.covariance[std::array<size_t,3>{0,7,35}[i]]=sample->variance[i];
        for(size_t i:{size_t(14),size_t(21),size_t(28)})message.pose.covariance[i]=message.twist.covariance[i]=1e6;
        message.twist.covariance[0]=.03*.03;message.twist.covariance[7]=.02*.02;message.twist.covariance[35]=.05*.05;
        stage(2);odom_pub_->publish(message);good=recent(sample->stamp);
        if(good){geometry_msgs::msg::TransformStamped tf;tf.header=message.header;tf.child_frame_id=base_;tf.transform.translation.x=sample->x;tf.transform.translation.y=sample->y;tf.transform.rotation=message.pose.pose.orientation;stage(3);broadcaster_->sendTransform(tf);good=recent(sample->stamp);}
      }
      std_msgs::msg::Bool health;health.data=valid&&good;stage(4);health_pub_->publish(health);
      if(good&&recent(sample->stamp)){std::lock_guard<std::mutex> lock(mutex_);completed_=steady_now();}
      if(!diagnostic.empty()){std_msgs::msg::String message;message.data=diagnostic;stage(5);status_pub_->publish(message);}
    }catch(const std::exception &error){std::lock_guard<std::mutex> lock(mutex_);output_error_=error.what();}
    publish_finished_.store(steady_now());stage(0);
  }
  void acknowledge(std_srvs::srv::Trigger::Response &response){
    std::lock_guard<std::mutex> lock(mutex_);double time=steady_now();auto &c=*core_;c.watchdog(time);
    if(!output_fault_.empty()&&c.fault.empty()){
      response.success=c.active&&!c.unknown_motion&&c.last_wire&&c.still_since&&c.last_wire->stamp-*c.still_since>=c.p.stationary_duration&&c.last_output&&recent(c.last_output->stamp)&&time-completed_<=max_age_;
      if(response.success)output_fault_.clear();response.message="Output recovery acknowledgement; AUTO still requires an explicit request";
    }else{response.success=c.acknowledge(time);response.message="Input-gap acknowledgement retains unknown-motion inhibition";}
  }
};

// Each wait set has its own thread. A blocked output callback cannot occupy
// the input executor or compete for its shared get-next-executable lock.
class NativeExecutors {
 public:
  explicit NativeExecutors(const std::shared_ptr<EncoderOdometry> &node){
    input_.add_node(node); // Default group: parameter services.
    input_.add_callback_group(node->input_group(),node->get_node_base_interface());
    output_.add_callback_group(node->publication_group(),node->get_node_base_interface());
  }
  void cancel(){input_.cancel();output_.cancel();}
  void spin(){
    std::exception_ptr output_error;
    std::thread output([&](){try{output_.spin();}catch(...){output_error=std::current_exception();input_.cancel();}});
    try{input_.spin();}catch(...){output_.cancel();output.join();throw;}
    output_.cancel();output.join();
    if(output_error)std::rethrow_exception(output_error);
  }
 private:
  rclcpp::executors::SingleThreadedExecutor input_,output_;
};
#ifndef RN_ODOMETRY_NO_MAIN
int main(int argc,char **argv){rclcpp::init(argc,argv);auto node=std::make_shared<EncoderOdometry>();NativeExecutors executor(node);executor.spin();rclcpp::shutdown();}

#endif
