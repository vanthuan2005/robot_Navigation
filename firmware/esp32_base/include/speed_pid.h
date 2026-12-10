#pragma once

// Mỗi đối tượng lưu trạng thái riêng, dùng một đối tượng cho mỗi bánh.
// Đầu vào và mục tiêu là RPM; đầu ra là PWM có dấu ở dạng số thực.
class SpeedPid
{
public:
    // Chưa cấu hình thì bộ điều khiển luôn trả về 0.
    SpeedPid();

    // Cấu hình hệ số và giới hạn PWM, đồng thời xóa trạng thái cũ.
    // Hệ số phải không âm, giới hạn phải chứa 0 và minimum < maximum.
    // Trả về false nếu dữ liệu sai; cấu hình hiện tại được giữ nguyên.
    bool configure(float kp, float ki, float kd,
                   float outputMinimum, float outputMaximum);

    // Xóa tích phân và lịch sử đạo hàm khi dừng hoặc đổi chế độ.
    void reset();

    // elapsedSeconds là thời gian thực tế giữa hai lần cập nhật, đơn vị giây.
    // Dữ liệu không hữu hạn hoặc thời gian không dương: bỏ qua lần cập nhật.
    float update(float targetRpm, float measuredRpm, float elapsedSeconds);

private:
    float kp_;
    float ki_;
    float kd_;
    float outputMinimum_;
    float outputMaximum_;

    // Lưu trực tiếp đóng góp tích phân theo đơn vị PWM.
    float integralOutput_;
    float previousMeasurement_;
    float lastOutput_;
    bool hasPreviousMeasurement_;
    bool configured_;
};

