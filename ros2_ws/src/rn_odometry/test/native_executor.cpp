#define RN_ODOMETRY_NO_MAIN
#include "../src/encoder_odometry.cpp"
#include <thread>
#include <atomic>
static void require(bool x,const char*m){if(!x)throw std::runtime_error(m);}
int main(int argc,char**argv){
 rclcpp::init(argc,argv);std::atomic<bool> block{false},entered{false},release{false},wheels{true};
 auto options=rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("geometry_id",int64_t(123)),rclcpp::Parameter("stationary_duration",.2)});
 auto node=std::make_shared<EncoderOdometry>(options,[&]{if(block.exchange(false)){entered=true;while(!release)std::this_thread::sleep_for(1ms);}});
 auto fixture=std::make_shared<rclcpp::Node>("rn_executor_fixture");auto pub=fixture->create_publisher<std_msgs::msg::String>("/base/wheel_state_latest",rclcpp::SensorDataQoS());unsigned seq=0;double start=steady_now();
 auto timer=fixture->create_wall_timer(20ms,[&]{if(!wheels)return;std_msgs::msg::String m;m.data=json{{"geometry_id",123},{"boot_id",7},{"sequence",++seq},{"mcu_uptime_ms",unsigned((steady_now()-start)*1000)},{"counts",{0,0}},{"target_rpm",{0.,0.}},{"flags",65},{"receipt_ros_ns",fixture->now().nanoseconds()}}.dump();pub->publish(m);});
 auto ack=fixture->create_client<std_srvs::srv::Trigger>("/base/odometry/acknowledge_gap");NativeExecutors executor(node);rclcpp::executors::SingleThreadedExecutor producer;producer.add_node(fixture);std::thread a([&]{executor.spin();}),b([&]{producer.spin();});
 auto wait=[&](auto condition,const char*msg,double seconds=6.){auto until=steady_now()+seconds;while(steady_now()<until){if(condition())return;std::this_thread::sleep_for(5ms);}throw std::runtime_error(msg);};int result=0;
 try{
  wait([&]{return node->diagnostics()["valid"].get<bool>();},"startup failed");auto before=node->diagnostics()["accepted"]["wheel"].get<unsigned>();block=true;wait([&]{return entered.load();},"hook not entered",1.);std::this_thread::sleep_for(3800ms);auto paused=node->diagnostics();
  require(paused["accepted"]["wheel"].get<unsigned>()>=before+90,"input stopped behind output");require(!paused["unknown_motion"].get<bool>(),"output failure hid measured trajectory");require(paused["fault"]=="odometry_publish_stale","output loss not latched");require(paused["first_fault"]["pipeline"]["pose_stamp_age_s"].get<double>()<.15,"pose stopped during publish block");release=true;std::this_thread::sleep_for(300ms);require(!node->diagnostics()["valid"].get<bool>(),"output automatically rearmed");
  auto f=ack->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());require(f.wait_for(2s)==std::future_status::ready&&f.get()->success,"output acknowledgement failed");wait([&]{return node->diagnostics()["valid"].get<bool>();},"output did not recover");
  wheels=false;wait([&]{return node->diagnostics()["unknown_motion"].get<bool>();},"wheel loss did not latch",1.);require(node->diagnostics()["fault"]=="wheel_stale","wrong input fault");wheels=true;std::this_thread::sleep_for(600ms);auto f2=ack->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());require(f2.wait_for(2s)==std::future_status::ready&&f2.get()->success,"input acknowledgement unavailable");std::this_thread::sleep_for(100ms);require(!node->diagnostics()["valid"].get<bool>()&&node->diagnostics()["unknown_motion"].get<bool>(),"input gap silently recovered");
  std::cout<<"PASS: 3.8s publication block keeps encoder live; input loss remains inhibited\n";
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';result=1;}
 release=true;executor.cancel();producer.cancel();a.join();b.join();rclcpp::shutdown();return result;
}
