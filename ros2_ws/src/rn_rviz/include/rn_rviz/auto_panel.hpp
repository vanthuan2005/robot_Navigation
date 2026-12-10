#pragma once

#include <chrono>
#include <QJsonObject>
#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

class QLabel;
class QPushButton;
class QTimer;
class QTableWidget;

namespace rn_rviz {
class AutoPanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit AutoPanel(QWidget * parent = nullptr);
  ~AutoPanel() override;
private:
  using Trigger = std_srvs::srv::Trigger;
  using Client = rclcpp::Client<Trigger>;
  using Clock = std::chrono::steady_clock;
  void tick();
  void request(const Client::SharedPtr & client);
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_subscription_;
  Client::SharedPtr arm_, stop_, reset_, pending_;
  int64_t request_id_ = 0;
  Clock::time_point status_at_{}, requested_at_{};
  QJsonObject status_;
  QPushButton * auto_button_;
  QPushButton * stop_button_;
  QPushButton * reset_button_;
  QLabel * state_label_;
  QLabel * result_label_;
  QLabel * blocked_label_;
  QTableWidget * readiness_table_;
  QTimer * timer_;
};
}  // namespace rn_rviz
