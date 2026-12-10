#ifndef ROBOT_PS3_CONTROL_H
#define ROBOT_PS3_CONTROL_H

// Lệnh tốc độ có dấu, không chứa PWM hay thuật toán PI.
struct Ps3DriveCommand
{
    int leftRpm;
    int rightRpm;
    bool connected;
    bool locked;
    bool manualRequested = false;
};

// Bắt đầu Bluetooth với địa chỉ thật của ESP32, không đổi MAC phần cứng.
bool ps3ControlInit();

// Đọc ảnh chụp lệnh mới nhất; dữ liệu quá hạn sẽ khóa và trả mục tiêu 0.
Ps3DriveCommand ps3ControlRead();

// Trả về true một lần khi nhận được cạnh nhấn mới của nút START.
bool ps3ControlTakeStartEvent();
bool ps3ControlTakeEmergencyEvent();

// Sự kiện nhấn Triangle/Square, mỗi lần nhấn chỉ trả về một lần.
bool ps3ControlTakeRecordStartEvent();
bool ps3ControlTakeRecordStopEvent();

// Khóa điều khiển khi nút dừng, lỗi PI hoặc lệnh dừng Serial xuất hiện.
void ps3ControlEmergencyStop();

#endif
