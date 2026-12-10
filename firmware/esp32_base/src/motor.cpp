#include <Arduino.h>
#include "debug_log.h"
#include "config.h"
#include "motor.h"

static bool motorReady = false;

// Điều khiển một driver BTS7960 bằng PWM có dấu
static void motorSetDriver(
    int speed,
    int leftPwmPin,
    int rightPwmPin,
    int rightEnablePin,
    int leftEnablePin)
{
    // Giới hạn giá trị đầu vào
    if (speed > PWM_MAX)
    {
        speed = PWM_MAX;
    }
    else if (speed < -PWM_MAX)
    {
        speed = -PWM_MAX;
    }

    // Vô hiệu hóa driver trước khi thay đổi đầu ra
    digitalWrite(rightEnablePin, LOW);
    digitalWrite(leftEnablePin, LOW);

    // Xóa PWM cũ để không cấp đồng thời hai chiều
    ledcWrite(leftPwmPin, 0);
    ledcWrite(rightPwmPin, 0);

    if (speed == 0)
    {
        return;
    }

    if (speed > 0)
    {
        ledcWrite(rightPwmPin, speed);
    }
    else
    {
        ledcWrite(leftPwmPin, -speed);
    }

    // Cho phép driver sau khi đã đặt PWM
    digitalWrite(rightEnablePin, HIGH);
    digitalWrite(leftEnablePin, HIGH);
}

void motorSetLeft(int speed)
{
    if (!motorReady)
    {
        return;
    }
    motorSetDriver(
        constrain(speed, -PWM_MAX, PWM_MAX) * LEFT_MOTOR_DIRECTION,
        L_LPWM,
        L_RPWM,
        L_R_EN,
        L_L_EN);
}

void motorSetRight(int speed)
{
    if (!motorReady)
    {
        return;
    }
    motorSetDriver(
        constrain(speed, -PWM_MAX, PWM_MAX) * RIGHT_MOTOR_DIRECTION,
        R_LPWM,
        R_RPWM,
        R_R_EN,
        R_L_EN);
}

void motorSetSpeed(int leftSpeed, int rightSpeed)
{
    motorSetLeft(leftSpeed);
    motorSetRight(rightSpeed);
}
void motorStop()
{
    // Vô hiệu hóa cả hai driver
    digitalWrite(L_R_EN, LOW);
    digitalWrite(L_L_EN, LOW);
    digitalWrite(R_R_EN, LOW);
    digitalWrite(R_L_EN, LOW);

    ledcWrite(L_LPWM, 0);
    ledcWrite(L_RPWM, 0);
    ledcWrite(R_LPWM, 0);
    ledcWrite(R_RPWM, 0);
}

void motorInit()
{
    motorReady = false;
    // Giữ driver vô hiệu hóa trong khi khởi tạo
    digitalWrite(L_R_EN, LOW);
    digitalWrite(L_L_EN, LOW);
    digitalWrite(R_R_EN, LOW);
    digitalWrite(R_L_EN, LOW);

    pinMode(L_R_EN, OUTPUT);
    pinMode(L_L_EN, OUTPUT);
    pinMode(R_R_EN, OUTPUT);
    pinMode(R_L_EN, OUTPUT);

    // Đặt các đầu vào PWM về mức thấp
    digitalWrite(L_LPWM, LOW);
    digitalWrite(L_RPWM, LOW);
    digitalWrite(R_LPWM, LOW);
    digitalWrite(R_RPWM, LOW);

    pinMode(L_LPWM, OUTPUT);
    pinMode(L_RPWM, OUTPUT);
    pinMode(R_LPWM, OUTPUT);
    pinMode(R_RPWM, OUTPUT);

    // Khởi tạo và kiểm tra từng đầu ra PWM
    const bool leftLowReady =
        ledcAttach(L_LPWM, PWM_FREQUENCY, PWM_RESOLUTION);

    const bool leftRightReady =
        ledcAttach(L_RPWM, PWM_FREQUENCY, PWM_RESOLUTION);

    const bool rightLowReady =
        ledcAttach(R_LPWM, PWM_FREQUENCY, PWM_RESOLUTION);

    const bool rightRightReady =
        ledcAttach(R_RPWM, PWM_FREQUENCY, PWM_RESOLUTION);

    if (!leftLowReady || !leftRightReady ||
        !rightLowReady || !rightRightReady)
    {
        ROBOT_PRINTLN("Loi khoi tao PWM. Driver dang bi vo hieu hoa.");
        return;
    }

    motorStop();
    motorReady = true;
    ROBOT_PRINTLN("Khoi tao Motor thanh cong.");
}
