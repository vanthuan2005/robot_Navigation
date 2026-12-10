#include "rn_rviz/auto_panel.hpp"

#include <atomic>
#include <QJsonDocument>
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
  state_label_ = new QLabel(tr("Đang chờ trạng thái robot…"), this);
  result_label_ = new QLabel(tr("Dừng robot, thả cần PS3 rồi nhấn AUTO. Không cần START."), this);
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
  layout->addWidget(result_label_);
  layout->addStretch();
  auto_button_->setEnabled(false);
  stop_button_->setEnabled(false);
  reset_button_->setEnabled(false);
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
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this]() {tick();});
  timer_->start(40);
}

AutoPanel::~AutoPanel() {
  timer_->stop();
  executor_.remove_node(node_);
}

void AutoPanel::request(const Client::SharedPtr & client) {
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

void AutoPanel::tick() {
  executor_.spin_some();
  const auto now = Clock::now();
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
  if (!fresh) {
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
  auto_button_->setEnabled(fresh && !pending_ && !armed && !prepared && fault.isEmpty() &&
    checks_ready && reason == "READY" && status_["still"].toBool() && arm_->service_is_ready());
  stop_button_->setEnabled(stop_->service_is_ready());
  reset_button_->setEnabled(fresh && !pending_ && !armed && !prepared &&
    !fault.isEmpty() && status_["still"].toBool() && reset_->service_is_ready());
}
}  // namespace rn_rviz

PLUGINLIB_EXPORT_CLASS(rn_rviz::AutoPanel, rviz_common::Panel)
