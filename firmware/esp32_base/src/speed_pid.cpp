#include "speed_pid.h"

#include <cmath>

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

SpeedPid::SpeedPid()
    : kp_(0.0f), ki_(0.0f), kd_(0.0f),
      outputMinimum_(0.0f), outputMaximum_(0.0f),
      integralOutput_(0.0f), previousMeasurement_(0.0f),
      lastOutput_(0.0f), hasPreviousMeasurement_(false), configured_(false)
{
}

bool SpeedPid::configure(float kp, float ki, float kd,
                         float outputMinimum, float outputMaximum)
{
    if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
        !std::isfinite(outputMinimum) || !std::isfinite(outputMaximum) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f ||
        outputMinimum >= outputMaximum ||
        outputMinimum > 0.0f || outputMaximum < 0.0f)
    {
        return false;
    }

    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    outputMinimum_ = outputMinimum;
    outputMaximum_ = outputMaximum;
    configured_ = true;
    reset();
    return true;
}

void SpeedPid::reset()
{
    integralOutput_ = 0.0f;
    previousMeasurement_ = 0.0f;
    lastOutput_ = 0.0f;
    hasPreviousMeasurement_ = false;
}

float SpeedPid::update(float targetRpm, float measuredRpm, float elapsedSeconds)
{
    if (!configured_)
    {
        return 0.0f;
    }

    if (!std::isfinite(targetRpm) || !std::isfinite(measuredRpm) ||
        !std::isfinite(elapsedSeconds) || elapsedSeconds <= 0.0f)
    {
        return lastOutput_;
    }

    const float error = targetRpm - measuredRpm;
    const float proportional = kp_ * error;

    // Đạo hàm trên tốc độ đo giúp tránh xung đạo hàm khi đổi mục tiêu.
    // Lần đầu chưa có mẫu trước nên đóng góp đạo hàm bằng 0.
    float derivative = 0.0f;
    if (hasPreviousMeasurement_ && kd_ > 0.0f)
    {
        derivative = -kd_ *
            (measuredRpm - previousMeasurement_) / elapsedSeconds;
    }

    const float integralChange = ki_ * error * elapsedSeconds;
    const float candidateIntegral = integralOutput_ + integralChange;
    const float candidateOutput = proportional + candidateIntegral + derivative;

    // Không nhận kết quả bị tràn số, giữ nguyên trạng thái lần hợp lệ trước.
    if (!std::isfinite(candidateIntegral) || !std::isfinite(candidateOutput))
    {
        return lastOutput_;
    }

    // Chống tích lũy: ngừng tích phân nếu nó đẩy đầu ra xa hơn giới hạn.
    // Vẫn cho phép tích phân thay đổi theo hướng đưa đầu ra về vùng hợp lệ.
    const bool pushesAboveLimit =
        candidateOutput > outputMaximum_ && integralChange > 0.0f;
    const bool pushesBelowLimit =
        candidateOutput < outputMinimum_ && integralChange < 0.0f;

    float nextIntegral = integralOutput_;
    if (!pushesAboveLimit && !pushesBelowLimit)
    {
        nextIntegral = clampOutput(
            candidateIntegral, outputMinimum_, outputMaximum_);
    }

    const float output = proportional + nextIntegral + derivative;
    if (!std::isfinite(output))
    {
        return lastOutput_;
    }

    integralOutput_ = nextIntegral;
    previousMeasurement_ = measuredRpm;
    hasPreviousMeasurement_ = true;
    lastOutput_ = clampOutput(output, outputMinimum_, outputMaximum_);
    return lastOutput_;
}
