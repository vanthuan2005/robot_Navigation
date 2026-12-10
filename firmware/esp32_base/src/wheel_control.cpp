#include "wheel_control.h"
#include "speed_pid.h"
#include "debug_log.h"

#include <cmath>
#include <Arduino.h>
#include "config.h"
#include "encoder.h"
#include "motor.h"

// Hàm nội bộ giới hạn giá trị, không phụ thuộc Arduino hay GPIO.
static float clampOutput(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

namespace
{
// Mỗi bánh chỉ có một PI, cùng hệ số cho mọi tốc độ đặt và hai chiều.
struct ControlledWheel
{
    SpeedPid pid;
    float target = 0.0f;
    int direction = 0;
    int pwm = 0;
    bool reversing = false;
    unsigned long reversalStartedMs = 0;
    unsigned long lastMotionMs = 0;
    int stoppedSampleCount = 0;
    int wrongDirectionSampleCount = 0;
};

ControlledWheel leftWheel;
ControlledWheel rightWheel;
EncoderRpm driveRpm = {0.0f, 0.0f};
bool driveReady = false;
bool driveFault = false;
unsigned long driveSampleMs = 0;

void stopWheel(ControlledWheel& wheel)
{
    wheel.target = 0.0f;
    wheel.pwm = 0;
    wheel.reversing = false;
    wheel.stoppedSampleCount = 0;
    wheel.wrongDirectionSampleCount = 0;
    wheel.pid.reset();
    // Giữ chiều đã chạy để nhận biết yêu cầu đảo chiều khi bánh còn trôi.
}

void latchDriveFault(const char* reason)
{
    if (!driveFault)
    {
        ROBOT_PRINTLN(reason);
    }
    driveFault = true;
    speedControlStop();
}

void setWheelTarget(ControlledWheel& wheel, float target, bool isLeftWheel)
{
    target = clampOutput(target, -DRIVE_MAX_RPM, DRIVE_MAX_RPM);
    if (target == wheel.target)
    {
        return;
    }
    const bool wasStopped = wheel.target == 0.0f;
    wheel.target = target;
    if (target == 0.0f)
    {
        stopWheel(wheel);
        return;
    }

    const int requestedDirection = target > 0.0f ? 1 : -1;
    if (wheel.direction != 0 && requestedDirection != wheel.direction)
    {
        // Ngắt PWM ngay; chỉ cho phép chiều mới sau khi bánh dừng gần hẳn.
        if (!wheel.reversing)
        {
            wheel.reversalStartedMs = millis();
            wheel.stoppedSampleCount = 0;
            wheel.wrongDirectionSampleCount = 0;
            ROBOT_PRINTF("[DAO CHIEU %lu ms] Banh %s: PWM=0, dang cho gan dung.\n",
                          wheel.reversalStartedMs,
                          isLeftWheel ? "trai" : "phai");
        }
        wheel.reversing = true;
        wheel.pwm = 0;
        wheel.pid.reset();
    }
    else
    {
        wheel.reversing = false;
        wheel.stoppedSampleCount = 0;
        wheel.wrongDirectionSampleCount = 0;
        wheel.direction = requestedDirection;
        if (wasStopped)
        {
            wheel.pid.reset();
            wheel.lastMotionMs = millis();
        }
    }
}

const char* updateWheel(ControlledWheel& wheel, float measuredRpm,
                        float elapsedSeconds, unsigned long nowMs, bool isLeftWheel)
{
    if (wheel.target == 0.0f)
    {
        wheel.pwm = 0;
        return nullptr;
    }
    if (wheel.reversing)
    {
        wheel.pwm = 0;
        const unsigned long elapsedMs = nowMs - wheel.reversalStartedMs;
        // Chỉ xác nhận dừng sau nhiều mẫu liên tiếp nằm trong ngưỡng cho phép.
        if (std::fabs(measuredRpm) <= DRIVE_STOP_THRESHOLD_RPM)
        {
            if (wheel.stoppedSampleCount < DRIVE_REVERSAL_STOP_CONFIRM_SAMPLES)
            {
                wheel.stoppedSampleCount++;
            }
        }
        else
        {
            wheel.stoppedSampleCount = 0;
        }

        if (elapsedMs >= static_cast<unsigned long>(DRIVE_REVERSAL_MIN_MS) &&
            wheel.stoppedSampleCount >= DRIVE_REVERSAL_STOP_CONFIRM_SAMPLES)
        {
            wheel.reversing = false;
            wheel.direction = wheel.target > 0.0f ? 1 : -1;
            wheel.wrongDirectionSampleCount = 0;
            wheel.pid.reset();
            wheel.lastMotionMs = nowMs;
            ROBOT_PRINTF("[DAO CHIEU %lu ms] Banh %s: da gan dung, bat dau chieu %s.\n",
                          nowMs,
                          isLeftWheel ? "trai" : "phai",
                          wheel.direction > 0 ? "tien" : "lui");
        }
        else
        {
            if (elapsedMs >= static_cast<unsigned long>(DRIVE_REVERSAL_TIMEOUT_MS))
            {
                return isLeftWheel
                    ? "Loi dao chieu: banh trai khong dung kip trong 2 giay."
                    : "Loi dao chieu: banh phai khong dung kip trong 2 giay.";
            }
            return nullptr;
        }
    }

    // Quy phản hồi về chiều đang yêu cầu, PI luôn điều chỉnh độ lớn PWM.
    // Ví dụ mục tiêu -15 và đo -14 tương ứng mục tiêu 15, phản hồi 14.
    const float feedbackRpm = wheel.direction * measuredRpm;
    if (feedbackRpm < -DRIVE_STOP_THRESHOLD_RPM)
    {
        // Bỏ qua một vài mẫu ngược đơn lẻ, chỉ chốt lỗi nếu tình trạng kéo dài.
        if (wheel.wrongDirectionSampleCount < DRIVE_WRONG_DIRECTION_CONFIRM_SAMPLES)
        {
            wheel.wrongDirectionSampleCount++;
        }
        if (wheel.wrongDirectionSampleCount >= DRIVE_WRONG_DIRECTION_CONFIRM_SAMPLES)
        {
            return isLeftWheel
                ? "Loi chieu quay: encoder banh trai bao quay nguoc muc tieu."
                : "Loi chieu quay: encoder banh phai bao quay nguoc muc tieu.";
        }
    }
    else
    {
        wheel.wrongDirectionSampleCount = 0;
    }
    if (feedbackRpm > 0.0f)
    {
        wheel.lastMotionMs = nowMs;
    }
    if (wheel.pwm != 0 && nowMs - wheel.lastMotionMs >=
        static_cast<unsigned long>(DRIVE_STALL_TIMEOUT_MS))
    {
        return isLeftWheel
            ? "Loi mat chuyen dong: banh trai co PWM nhung khong co xung encoder."
            : "Loi mat chuyen dong: banh phai co PWM nhung khong co xung encoder.";
    }

    const float output = wheel.pid.update(
        std::fabs(wheel.target), feedbackRpm, elapsedSeconds);
    wheel.pwm = wheel.direction * static_cast<int>(lroundf(output));
    return nullptr;
}
}

bool speedControlInit()
{
    speedControlStop();
    const bool leftReady = leftWheel.pid.configure(
        LEFT_PID_KP, LEFT_PID_KI, LEFT_PID_KD, 0, DRIVE_PWM_LIMIT);
    const bool rightReady = rightWheel.pid.configure(
        RIGHT_PID_KP, RIGHT_PID_KI, RIGHT_PID_KD, 0, DRIVE_PWM_LIMIT);
    driveReady = leftReady && rightReady;
    driveFault = !driveReady;
    leftWheel.direction = rightWheel.direction = 0;
    driveSampleMs = millis();
    return driveReady;
}

void speedControlStop()
{
    stopWheel(leftWheel);
    stopWheel(rightWheel);
    motorStop();
}

void speedControlSetTargets(float leftRpm, float rightRpm)
{
    if (!std::isfinite(leftRpm) || !std::isfinite(rightRpm))
    {
        latchDriveFault("Loi: muc tieu RPM khong hop le. Da dung.");
        return;
    }
    if (!driveReady || driveFault)
    {
        speedControlStop();
        return;
    }
    const int previousLeftPwm = leftWheel.pwm;
    const int previousRightPwm = rightWheel.pwm;
    setWheelTarget(leftWheel, leftRpm, true);
    setWheelTarget(rightWheel, rightRpm, false);
    // Áp dụng ngay PWM bằng 0 khi thả nút hoặc yêu cầu đảo chiều.
    if (leftWheel.pwm != previousLeftPwm || rightWheel.pwm != previousRightPwm)
    {
        motorSetSpeed(leftWheel.pwm, rightWheel.pwm);
    }
}

void speedControlUpdate()
{
    if (!encoderUpdate())
    {
        return;
    }
    const unsigned long nowMs = millis();
    const float elapsedSeconds = (nowMs - driveSampleMs) / 1000.0f;
    driveSampleMs = nowMs;
    driveRpm = encoderReadRpm();
    if (!driveReady || driveFault)
    {
        speedControlStop();
        return;
    }
    const char* faultReason = updateWheel(
        leftWheel, driveRpm.left, elapsedSeconds, nowMs, true);
    if (faultReason == nullptr)
    {
        faultReason = updateWheel(
            rightWheel, driveRpm.right, elapsedSeconds, nowMs, false);
    }
    if (faultReason != nullptr)
    {
        latchDriveFault(faultReason);
        return;
    }
    motorSetSpeed(leftWheel.pwm, rightWheel.pwm);
}

bool speedControlClearFault()
{
    if (!driveReady || std::fabs(driveRpm.left) > DRIVE_STOP_THRESHOLD_RPM ||
        std::fabs(driveRpm.right) > DRIVE_STOP_THRESHOLD_RPM)
    {
        return false;
    }
    speedControlStop();
    driveFault = false;
    return true;
}

WheelSpeedState speedControlRead()
{
    return {leftWheel.target, rightWheel.target, driveRpm.left, driveRpm.right,
            leftWheel.pwm, rightWheel.pwm, driveFault};
}
