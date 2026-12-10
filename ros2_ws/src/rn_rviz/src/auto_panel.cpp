#include "rn_rviz/auto_panel.hpp"

#include <atomic>
#include <QJsonDocument>
#include <QFileInfo>
#include <QLocalSocket>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <QHeaderView>
#include <QTableWidget>
#include <pluginlib/class_list_macros.hpp>

namespace rn_rviz {
AutoPanel::AutoPanel(QWidget * parent) : rviz_common::Panel(parent) {
  auto * layout = new QVBoxLayout(this);
  auto_button_ = new QPushButton(tr("AUTO"), this);
  stop_button_ = new QPushButton(tr("DỪNG"), this);
  reset_button_ = new QPushButton(tr("Xóa lỗi"), this);
  restart_button_ = new QPushButton(tr("Khởi động lại phiên"), this);
  restart_button_->setToolTip(tr("Dừng và mở lại camera/điều hướng trên Jetson. Cần đặt lại pose; AUTO tắt."));
  restart_socket_ = new QLocalSocket(this);
  state_label_ = new QLabel(tr("Đang chờ trạng thái robot…"), this);
  result_label_ = new QLabel(tr("Giữ robot đứng yên, đặt pose rồi nhấn AUTO. PS3 không bắt buộc với firmware mới."), this);
  blocked_label_ = new QLabel(this);
  blocked_label_->setWordWrap(true);
  blocked_label_->setTextFormat(Qt::PlainText);
  readiness_table_ = new QTableWidget(9, 3, this);
  readiness_table_->setHorizontalHeaderLabels({tr("Thành phần"), tr("Trạng thái"), tr("Lý do")});
  readiness_table_->verticalHeader()->hide();
  readiness_table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  readiness_table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  readiness_table_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
  readiness_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  readiness_table_->setMinimumHeight(280);
  state_label_->setWordWrap(true);
  result_label_->setWordWrap(true);
  // ROS reason/response text is plain text, never Qt rich text.
  state_label_->setTextFormat(Qt::PlainText);
  result_label_->setTextFormat(Qt::PlainText);
  layout->addWidget(state_label_);
  layout->addWidget(readiness_table_);
  layout->addWidget(blocked_label_);
  layout->addWidget(auto_button_);
  layout->addWidget(stop_button_);
  layout->addWidget(reset_button_);
  layout->addWidget(restart_button_);
  layout->addWidget(result_label_);
  layout->addStretch();
  auto_button_->setEnabled(false);
  stop_button_->setEnabled(false);
  reset_button_->setEnabled(false);
  restart_button_->setEnabled(false);
  static std::atomic<unsigned> instance{0};
  node_ = std::make_shared<rclcpp::Node>("rviz_auto_panel_" + std::to_string(++instance),
    rclcpp::NodeOptions().use_global_arguments(false));
  executor_.add_node(node_);
  arm_ = node_->create_client<Trigger>("/navigation/arm_auto");
  stop_ = node_->create_client<Trigger>("/navigation/stop");
  reset_ = node_->create_client<Trigger>("/navigation/reset_fault");
  status_subscription_ = node_->create_subscription<std_msgs::msg::String>(
    "/navigation/status", rclcpp::SensorDataQoS().keep_last(1), [this](const std_msgs::msg::String & msg) {
      const auto document = QJsonDocument::fromJson(QByteArray::fromStdString(msg.data));
      if (document.isObject()) {
        status_ = document.object();
        status_at_ = Clock::now();
      }
    });
  connect(auto_button_, &QPushButton::clicked, this, [this]() {request(arm_);});
  connect(stop_button_, &QPushButton::clicked, this, [this]() {request(stop_);});
  connect(reset_button_, &QPushButton::clicked, this, [this]() {request(reset_);});
  connect(restart_button_, &QPushButton::clicked, this, [this]() {restartSession();});
  connect(restart_socket_, &QLocalSocket::connected, this, [this]() {
    restart_socket_->write("{\"action\":\"restart\"}\n");
  });
  connect(restart_socket_, &QLocalSocket::readyRead, this, [this]() {
    restart_buffer_ += restart_socket_->readAll();
    int newline;
    while ((newline = restart_buffer_.indexOf('\n')) >= 0) {
      const auto document = QJsonDocument::fromJson(restart_buffer_.left(newline));
      restart_buffer_.remove(0, newline + 1);
      const auto reply = document.object();
      const auto state = reply["state"].toString();
      const auto message = reply["message"].toString();
      if (state == "running") {result_label_->setText(message);}
      else if (state == "done" || state == "error") {finishRestart(message);}
    }
  });
  connect(restart_socket_, &QLocalSocket::errorOccurred,
    this, [this](QLocalSocket::LocalSocketError error) {
      // A final response can arrive with EOF; drain it before reporting a disconnect.
      if (error == QLocalSocket::PeerClosedError && restart_socket_->bytesAvailable()) {return;}
      if (restarting_) {finishRestart(tr("Mất kết nối bộ khởi động lại. Kiểm tra Jetson; không tự gửi lại yêu cầu."));}
    });
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this]() {tick();});
  timer_->start(40);
}

AutoPanel::~AutoPanel() {
  timer_->stop();
  restart_socket_->abort();
  executor_.remove_node(node_);
}

void AutoPanel::request(const Client::SharedPtr & client) {
  if (restarting_ && client != stop_) {return;}
  if (!client->service_is_ready()) {
    result_label_->setText(tr("Chưa kết nối dịch vụ điều hướng."));
    return;
  }
  // STOP may supersede an outstanding AUTO request; never retry AUTO silently.
  if (pending_) {
    if (client != stop_) {return;}
    pending_->remove_pending_request(request_id_);
    pending_.reset();
  }
  pending_ = client;
  requested_at_ = Clock::now();
  result_label_->setText(tr("Đã gửi yêu cầu, đang chờ Jetson…"));
  auto_button_->setEnabled(false);
  reset_button_->setEnabled(false);
  const auto sent = client->async_send_request(std::make_shared<Trigger::Request>(),
    [this](Client::SharedFuture future) {
      const auto response = future.get();
      result_label_->setText((response->success ? tr("Đã nhận: ") : tr("Từ chối: ")) +
        QString::fromStdString(response->message));
      pending_.reset();
    });
  request_id_ = sent.request_id;
}

void AutoPanel::restartSession() {
  if (restarting_) {return;}
  if (pending_) {pending_->remove_pending_request(request_id_); pending_.reset();}
  restart_socket_->abort();
  restarting_ = true;
  restart_at_ = Clock::now();
  restart_buffer_.clear();
  status_ = QJsonObject();
  status_at_ = Clock::time_point{};
  auto_button_->setEnabled(false);
  reset_button_->setEnabled(false);
  restart_button_->setEnabled(false);
  result_label_->setText(tr("Đang yêu cầu mở phiên mới trên Jetson…"));
  const auto root = qEnvironmentVariable("RN_ROOT", "/workspace");
  restart_socket_->connectToServer(root + "/runtime/restart-session.sock");
}

void AutoPanel::finishRestart(const QString & message) {
  restarting_ = false;
  status_ = QJsonObject();
  status_at_ = Clock::time_point{};
  result_label_->setText(message);
  restart_socket_->abort();
}

void AutoPanel::tick() {
  executor_.spin_some();
  const auto now = Clock::now();
  if (restarting_ && now - restart_at_ > std::chrono::seconds(80)) {
    finishRestart(tr("Chưa xác nhận mở phiên mới. Kiểm tra Jetson trước khi thử lại."));
  }
  const auto root = qEnvironmentVariable("RN_ROOT", "/workspace");
  restart_button_->setEnabled(!restarting_ && QFileInfo::exists(root + "/runtime/restart-session.sock"));
  if (pending_ && now - requested_at_ > std::chrono::seconds(2)) {
    pending_->remove_pending_request(request_id_);
    pending_.reset();
    result_label_->setText(tr("Chưa xác nhận yêu cầu. Kiểm tra trạng thái hoặc nhấn DỪNG."));
  }
  const bool fresh = now - status_at_ < std::chrono::milliseconds(500);
  const bool armed = status_["armed"].toBool();
  const bool prepared = status_["permit"].toBool();
  const auto fault = status_["fault"].toString();
  const auto reason = status_["reason"].toString();
  const auto checks = status_["readiness"].toObject();
  const QStringList keys = {"camera", "base", "odom", "scan", "localization", "navigation", "laptop", "calibration", "runtime"};
  const QStringList labels = {tr("Camera"), tr("Base / PS3"), tr("Odometry"), tr("Scan"),
    tr("Định vị"), tr("Điều hướng"), tr("Laptop"), tr("Hiệu chuẩn"), tr("Cấu hình / TF")};
  bool checks_ready = true;
  QStringList blockers;
  for (int row = 0; row < keys.size(); ++row) {
    const auto check = checks[keys[row]].toObject();
    const bool present = !check.isEmpty();
    const bool ready = fresh && present && check["ready"].toBool();
    const bool blocking = check["blocking"].toBool(true);
    const auto detail = fresh && present ? check["reason"].toString() : tr("Chưa có dữ liệu mới");
    if (blocking && !ready) {checks_ready = false; blockers.append(labels[row] + ": " + detail);}
    const QStringList values = {labels[row], ready ? tr("Sẵn sàng") : blocking ? tr("Chưa sẵn sàng") : tr("Không bắt buộc"), detail};
    for (int col = 0; col < 3; ++col) {
      if (!readiness_table_->item(row, col)) {readiness_table_->setItem(row, col, new QTableWidgetItem());}
      readiness_table_->item(row, col)->setText(values[col]);
      readiness_table_->item(row, col)->setToolTip(values[col]);
    }
  }
  readiness_table_->resizeRowsToContents();
  if (fresh && !status_["still"].toBool()) {blockers.append(tr("Robot chưa đứng yên hoặc target bánh chưa bằng 0"));}
  const auto rejection = status_["rejection"].toString();
  blocked_label_->setText(!blockers.isEmpty() ? tr("AUTO bị chặn:\n") + blockers.join("\n") :
    (!rejection.isEmpty() ? tr("Yêu cầu gần nhất: ") + rejection : QString()));
  if (restarting_) {
    state_label_->setText(tr("Đang khởi động lại phiên Jetson…"));
  } else if (!fresh) {
    state_label_->setText(tr("Mất trạng thái robot"));
  } else if (armed) {
    state_label_->setText(tr("AUTO đang bật"));
  } else if (prepared) {
    state_label_->setText(tr("Đang chờ ESP32 xác nhận AUTO"));
  } else if (!fault.isEmpty()) {
    state_label_->setText(tr("Lỗi: ") + fault);
  } else if (!status_["still"].toBool()) {
    state_label_->setText(tr("Robot chưa đứng yên"));
  } else {
    state_label_->setText(reason == "READY" ? tr("Sẵn sàng mở AUTO") : reason);
  }
  auto_button_->setEnabled(!restarting_ && fresh && !pending_ && !armed && !prepared && fault.isEmpty() &&
    checks_ready && reason == "READY" && status_["still"].toBool() && arm_->service_is_ready());
  stop_button_->setEnabled(stop_->service_is_ready());
  reset_button_->setEnabled(!restarting_ && fresh && !pending_ && !armed && !prepared &&
    !fault.isEmpty() && status_["still"].toBool() && reset_->service_is_ready());
}
}  // namespace rn_rviz

PLUGINLIB_EXPORT_CLASS(rn_rviz::AutoPanel, rviz_common::Panel)
