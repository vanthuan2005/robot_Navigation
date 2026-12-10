// Real plugin loading and Qt button clicks; fake ROS services, no robot hardware.
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <QApplication>
#include <QDir>
#include <QPushButton>
#include <QTableWidget>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLocalServer>
#include <QLocalSocket>
#include <QTemporaryDir>
#include <pluginlib/class_loader.hpp>
#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;
using Trigger = std_srvs::srv::Trigger;
static void require(bool condition, const char * message) {
  if (!condition) {throw std::runtime_error(message);}
}

int main(int argc, char ** argv) {
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  try {
    QTemporaryDir folder;
    require(folder.isValid(), "Temporary restart socket directory unavailable");
    qputenv("RN_ROOT", folder.path().toUtf8());
    QDir().mkpath(folder.path() + "/runtime");
    QLocalServer restart_server;
    require(restart_server.listen(folder.path() + "/runtime/restart-session.sock"), "Restart listener failed");
    pluginlib::ClassLoader<rviz_common::Panel> loader("rviz_common", "rviz_common::Panel");
    auto panel = loader.createSharedInstance("rn_rviz/AutoPanel");
    auto node = std::make_shared<rclcpp::Node>("auto_panel_test_server");
    auto publisher = node->create_publisher<std_msgs::msg::String>("/navigation/status", 1);
    unsigned arms = 0, stops = 0, resets = 0;
    bool accept = true;
    auto make_service = [&](const char * topic, unsigned & count) {
        return node->create_service<Trigger>(topic,
          [&count, &accept](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            ++count;
            response->success = accept;
            response->message = accept ? "accepted; waiting for base" : "robot is moving";
          });
      };
    auto arm = make_service("/navigation/arm_auto", arms);
    auto stop = make_service("/navigation/stop", stops);
    auto reset = make_service("/navigation/reset_fault", resets);
    QPushButton * auto_button = nullptr;
    QPushButton * stop_button = nullptr;
    QPushButton * reset_button = nullptr;
    QPushButton * restart_button = nullptr;
    for (auto * button : panel->findChildren<QPushButton *>()) {
      if (button->text() == "AUTO") {auto_button = button;}
      if (button->text() == QString::fromUtf8("DỪNG")) {stop_button = button;}
      if (button->text() == QString::fromUtf8("Xóa lỗi")) {reset_button = button;}
      if (button->text() == QString::fromUtf8("Khởi động lại phiên")) {restart_button = button;}
    }
    require(auto_button && stop_button && reset_button && restart_button, "Missing panel buttons");
    require(!auto_button->isEnabled(), "AUTO enabled before robot status");
    auto spin = [&](const std::string & status, std::chrono::milliseconds duration = 650ms) {
        const auto until = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < until) {
          if (!status.empty()) {
            std_msgs::msg::String message; message.data = status; publisher->publish(message);
          }
          rclcpp::spin_some(node);
          app.processEvents();
          std::this_thread::sleep_for(10ms);
        }
      };
    QJsonObject check;
    check["ready"] = true; check["blocking"] = true; check["reason"] = "OK";
    QJsonObject checks;
    for (const auto & key : {"camera", "base", "odom", "scan", "localization", "navigation", "laptop", "calibration", "runtime"}) {checks[key] = check;}
    auto calibration = check; calibration["ready"] = false; calibration["blocking"] = false;
    calibration["reason"] = "No calibration report; informational"; checks["calibration"] = calibration;
    QJsonObject ready_object;
    ready_object["armed"] = false; ready_object["permit"] = false; ready_object["still"] = true;
    ready_object["fault"] = ""; ready_object["reason"] = "READY"; ready_object["readiness"] = checks;
    const std::string ready = QJsonDocument(ready_object).toJson(QJsonDocument::Compact).toStdString();
    spin(ready, 1500ms);
    require(auto_button->isEnabled(), "Stationary READY did not enable AUTO");
    auto * table = panel->findChild<QTableWidget *>();
    require(table && table->rowCount() == 9, "Readiness table missing");
    auto blocked_object = ready_object;
    auto blocked_checks = checks;
    auto camera = check; camera["ready"] = false; camera["reason"] = "Camera stale";
    blocked_checks["camera"] = camera; blocked_object["readiness"] = blocked_checks;
    spin(QJsonDocument(blocked_object).toJson(QJsonDocument::Compact).toStdString());
    require(!auto_button->isEnabled(), "Camera readiness did not block AUTO");
    require(table->item(0, 2)->text() == "Camera stale", "Missing camera rejection reason");
    spin(ready);
    auto_button->click();
    spin(ready);
    require(arms == 1, "One AUTO click must send exactly one service request");
    spin(ready);
    require(arms == 1, "AUTO retried without an operator click");
    spin(R"({"armed":false,"permit":false,"still":false,"fault":"","reason":"READY"})");
    require(!auto_button->isEnabled(), "AUTO enabled while moving");
    auto_button->click(); spin("");
    require(arms == 1, "Moving click sent an AUTO request");
    spin(R"({"armed":true,"permit":true,"still":true,"fault":"","reason":"AUTO"})");
    require(!auto_button->isEnabled() && stop_button->isEnabled(), "Invalid armed controls");
    stop_button->click(); spin(ready);
    require(stops == 1, "STOP did not reach supervisor");
    spin(R"({"armed":false,"permit":false,"still":true,"fault":"operator_stop","reason":"operator_stop"})");
    require(!auto_button->isEnabled() && reset_button->isEnabled(), "Invalid fault controls");
    reset_button->click(); spin(ready);
    require(resets == 1 && arms == 1, "Reset must not rearm AUTO");
    accept = false;
    auto_button->click(); spin(ready);
    require(arms == 2, "Rejected request was retried");
    spin("");
    require(!auto_button->isEnabled(), "AUTO enabled after status expired");
    spin(ready);
    require(auto_button->isEnabled() && arms == 2, "Reconnect automatically rearmed AUTO");
    spin("");
    require(restart_button->isEnabled(), "Restart must work without fresh ROS status");
    restart_button->click();
    spin("", 150ms);
    require(!restart_button->isEnabled() && !auto_button->isEnabled(), "Restart did not inhibit duplicate/AUTO clicks");
    require(restart_server.hasPendingConnections(), "Restart button did not reach host bridge");
    auto * restart_socket = restart_server.nextPendingConnection();
    require(restart_socket->readAll() == "{\"action\":\"restart\"}\n", "Unexpected restart command");
    restart_button->click();
    require(!restart_server.hasPendingConnections(), "Duplicate restart was sent");
    restart_socket->write("{\"state\":\"done\",\"message\":\"Set a new pose; AUTO off\"}\n");
    restart_socket->flush();
    spin("", 150ms);
    require(restart_button->isEnabled() && !auto_button->isEnabled(), "Restart completion restored stale AUTO readiness");
    require(arms == 2, "Restart sent an AUTO request");
    restart_server.close();
    spin("", 100ms);
    require(!restart_button->isEnabled(), "Restart enabled without a host bridge");
    std::cout << "PASS: RViz plugin, one-click AUTO, moving/stale/fault gates, STOP, reset, no retry\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
