#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

// Số đếm của hai bánh tại cùng thời điểm đọc
struct EncoderCounts
{
    int32_t left;
    int32_t right;
};

// Khởi tạo GPIO và ngắt encoder
void encoderInit();

// Đọc đồng thời số đếm hai bánh
EncoderCounts encoderReadCounts();


// Tốc độ có dấu của hai bánh, đơn vị vòng/phút
struct EncoderRpm
{
    float left;
    float right;
};

// Cập nhật RPM khi đã đủ khoảng thời gian lấy mẫu
// Trả về true chỉ khi vừa có mẫu RPM mới để PID không dùng lặp mẫu cũ.
bool encoderUpdate();

// Đọc kết quả RPM gần nhất
EncoderRpm encoderReadRpm();


#endif
