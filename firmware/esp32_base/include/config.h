
#ifndef CONFIG_H
#define CONFIG_H
#include "base_geometry.h"


// =====================================
// CẤU HÌNH BTS7960 - ĐỘNG CƠ TRÁI
// =====================================

const int L_LPWM = 25;
const int L_RPWM = 26;
const int L_R_EN = 27;
const int L_L_EN = 14;

// =====================================
// CẤU HÌNH BTS7960 - ĐỘNG CƠ PHẢI
// =====================================

const int R_LPWM = 15;
const int R_RPWM = 2;
const int R_R_EN = 0;
const int R_L_EN = 4;

// =====================================
// CẤU HÌNH ENCODER - ĐỘNG CƠ TRÁI
// =====================================

const int L_EA = 16;
const int L_EB = 17;

// =====================================
// CẤU HÌNH ENCODER - ĐỘNG CƠ PHẢI
// =====================================

const int R_EA = 5;
const int R_EB = 18;

// =====================================
// CẤU HÌNH PWM
// =====================================

const int PWM_MAX = 255;
const int PWM_FREQUENCY = 20000;
const int PWM_RESOLUTION = 8;
// Đảo chiều tín hiệu motor để tốc độ đặt dương làm robot tiến.
const int LEFT_MOTOR_DIRECTION = -1;
const int RIGHT_MOTOR_DIRECTION = -1;
// Quy ước chiều dương khi bánh quay theo hướng robot tiến
const int LEFT_ENCODER_DIRECTION = -1;
const int RIGHT_ENCODER_DIRECTION = -1;

// Số đếm trên một vòng bánh với ngắt cạnh lên kênh A
const int ENCODER_COUNTS_PER_REVOLUTION = BASE_COUNTS_PER_REVOLUTION;


// Khoảng thời gian tối thiểu giữa hai lần tính RPM
const int ENCODER_SAMPLE_INTERVAL_MS = 20;
// Không có cạnh encoder trong khoảng này thì tốc độ được xem là bằng 0.
const int ENCODER_ZERO_TIMEOUT_MS = 200;

// Hệ số PI đã hiệu chỉnh trên robot; Kd giữ bằng 0.
const float LEFT_PID_KP = 0.6f;
const float LEFT_PID_KI = 7.0f;
const float LEFT_PID_KD = 0.0f;
const float RIGHT_PID_KP = 2.0f;
const float RIGHT_PID_KI = 10.0f;
const float RIGHT_PID_KD = 0.0f;

// Giới hạn tốc độ và an toàn cho điều khiển hai bánh.
const int DRIVE_MAX_RPM = 30;
const int DRIVE_INNER_RPM = 15;
const int DRIVE_PWM_LIMIT = 150;
const int PS3_PACKET_TIMEOUT_MS = 500;
const int DRIVE_STOP_THRESHOLD_RPM = 3;
const int DRIVE_REVERSAL_MIN_MS = 500;
const int DRIVE_REVERSAL_STOP_CONFIRM_SAMPLES = 5;
const int DRIVE_WRONG_DIRECTION_CONFIRM_SAMPLES = 3;
const int DRIVE_REVERSAL_TIMEOUT_MS = 2000;
const int DRIVE_STALL_TIMEOUT_MS = 1500;
const int DRIVE_TELEMETRY_INTERVAL_MS = 200;

// LED báo trạng thái ghi rosbag, LED ngoài phải có điện trở nối tiếp.
const int RECORD_STATUS_LED_PIN = 32;
// Không lặp REC_START vô hạn khi đường Jetson TX -> ESP32 RX mất ACK.
const int RECORD_START_ACK_TIMEOUT_MS = 30000;

#endif
