// Humble's Python executor drops MessageInfo. Read the actual RMW publisher GID
// in rclcpp; never infer map->odom ownership from all /tf endpoint names.
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

using Clock = std::chrono::steady_clock;
class AuthorityMonitor : public rclcpp::Node {
public:
  explicit AuthorityMonitor(bool probe) : Node("navigation_tf_authorities") {
    const bool allow_static = declare_parameter<bool>("allow_static_anchor", false);
    if (!probe) {
      // The Python safety nodes only look up this direct edge. Forward actual
      // samples, never a timer-generated TF or a refreshed source timestamp.
      filtered_ = create_publisher<tf2_msgs::msg::TFMessage>(
        "/navigation/map_to_odom_tf", rclcpp::QoS(1).reliable());
      if (allow_static) static_filtered_ = create_publisher<tf2_msgs::msg::TFMessage>(
        "/navigation/map_to_odom_tf_static", rclcpp::QoS(1).reliable().transient_local());
    }
    auto callback = [this](tf2_msgs::msg::TFMessage::ConstSharedPtr message,
        const rclcpp::MessageInfo & info, bool fixed) {
        tf2_msgs::msg::TFMessage selected;
        std::ostringstream hex;
        for (auto byte : info.get_rmw_message_info().publisher_gid.data) {
          hex << std::hex << std::setfill('0') << std::setw(2) << static_cast<unsigned>(byte);
        }
        for (const auto & tf : message->transforms) {
          if(frame(tf.header.frame_id)=="odom"&&frame(tf.child_frame_id)=="base_footprint"){
            if(fixed)static_odom_.insert(hex.str());else odom_sources_[hex.str()]=Clock::now();
          }

          if (frame(tf.header.frame_id) == "map" && frame(tf.child_frame_id) == "odom") {
            if (fixed) {static_sources_.insert(hex.str()); if (static_filtered_) selected.transforms.push_back(tf);}
            else {
              dynamic_sources_[hex.str()] = Clock::now();
              selected.transforms.push_back(tf);
            }
          }
        }
        if (!selected.transforms.empty()) {
          if (fixed && static_filtered_) static_filtered_->publish(selected);
          else if (!fixed && filtered_) filtered_->publish(selected);
        }
      };
    dynamic_ = create_subscription<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100).best_effort(),
      [callback](tf2_msgs::msg::TFMessage::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {callback(msg, info, false);});
    static_ = create_subscription<tf2_msgs::msg::TFMessage>("/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [callback](tf2_msgs::msg::TFMessage::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {callback(msg, info, true);});
    if (!probe) {
      publisher_ = create_publisher<std_msgs::msg::String>("/navigation/tf_authorities", 1);
      timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
        std_msgs::msg::String message; message.data = report(); publisher_->publish(message);
      });
    }
  }
  std::string report() const {
    auto sources = static_sources_;
    const auto now = Clock::now();
    for (const auto & item : dynamic_sources_) {
      if (now-item.second < std::chrono::seconds(3)) {sources.insert(item.first);}
    }
    std::set<std::string> dynamic;
    for (const auto & item : dynamic_sources_) if (now-item.second < std::chrono::seconds(3)) dynamic.insert(item.first);
    std::set<std::string> odom;
    for(const auto &item:odom_sources_)if(now-item.second<std::chrono::milliseconds(300))odom.insert(item.first);
    return "{\"odom_to_base_sources\":"+array(odom)+",\"static_odom_sources\":"+array(static_odom_)+",\"map_to_odom_sources\":" + array(sources) + ",\"static_sources\":" + array(static_sources_) +
      ",\"dynamic_sources\":" + array(dynamic) + "}";
  }
private:
  static std::string frame(std::string value) {
    value.erase(0, value.find_first_not_of('/')); return value;
  }
  static std::string array(const std::set<std::string> & values) {
    std::string result = "[";
    for (const auto & value : values) {if (result.size() > 1) {result += ",";} result += "\""+value+"\"";}
    return result+"]";
  }
  std::map<std::string, Clock::time_point> dynamic_sources_,odom_sources_;
  std::set<std::string> static_odom_;
  std::set<std::string> static_sources_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr dynamic_, static_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr filtered_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr static_filtered_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char ** argv) {
  bool probe = false;
  for (int i=1; i<argc; ++i) {if (std::string(argv[i]) == "--probe") {probe=true;}}
  rclcpp::init(argc, argv);
  auto node = std::make_shared<AuthorityMonitor>(probe);
  if (probe) {
    const auto until = Clock::now()+std::chrono::seconds(3);
    while (rclcpp::ok() && Clock::now()<until) {rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
    std::cout << node->report() << std::endl;
  } else {rclcpp::spin(node);}
  rclcpp::shutdown(); return 0;
}
