
#ifndef MOTOR_H
#define MOTOR_H

// Khởi tạo động cơ
void motorInit();

// Điều khiển động cơ trái
void motorSetLeft(int speed);

// Điều khiển động cơ phải
void motorSetRight(int speed);

// Điều khiển đồng thời hai động cơ
void motorSetSpeed(int leftSpeed, int rightSpeed);

// Dừng cả hai động cơ
void motorStop();

#endif
