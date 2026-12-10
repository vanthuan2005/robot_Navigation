#include <Arduino.h>
#include "config.h"
#include "encoder.h"

static volatile int32_t leftCount = 0;
static volatile int32_t rightCount = 0;
static volatile unsigned long leftLastPulseUs = 0;
static volatile unsigned long rightLastPulseUs = 0;

static portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// Dữ liệu lấy mẫu, chỉ sử dụng trong luồng chương trình chính
static EncoderCounts previousCounts = {0, 0};
static EncoderRpm currentRpm = {0.0f, 0.0f};
static unsigned long previousSampleTimeMs = 0;
static unsigned long previousLeftPulseUs = 0;
static unsigned long previousRightPulseUs = 0;

// Ngắt tại cạnh lên kênh A của encoder trái
static void ARDUINO_ISR_ATTR encoderLeftInterrupt()
{
    const int direction = digitalRead(L_EB) == HIGH ? 1 : -1;

    portENTER_CRITICAL_ISR(&encoderMux);
    leftCount += direction * LEFT_ENCODER_DIRECTION;
    leftLastPulseUs = micros();
    portEXIT_CRITICAL_ISR(&encoderMux);
}

// Ngắt tại cạnh lên kênh A của encoder phải
static void ARDUINO_ISR_ATTR encoderRightInterrupt()
{
    const int direction = digitalRead(R_EB) == HIGH ? 1 : -1;

    portENTER_CRITICAL_ISR(&encoderMux);
    rightCount += direction * RIGHT_ENCODER_DIRECTION;
    rightLastPulseUs = micros();
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void encoderInit()
{
    // Tín hiệu A/B đã có mức logic phù hợp với ESP32
    pinMode(L_EA, INPUT);
    pinMode(L_EB, INPUT);
    pinMode(R_EA, INPUT);
    pinMode(R_EB, INPUT);

    attachInterrupt(
        digitalPinToInterrupt(L_EA),
        encoderLeftInterrupt,
        RISING);

    attachInterrupt(
        digitalPinToInterrupt(R_EA),
        encoderRightInterrupt,
        RISING);

    // Lấy mốc ban đầu sau khi đã bật ngắt
    previousCounts = encoderReadCounts();
    currentRpm = {0.0f, 0.0f};
    previousSampleTimeMs = millis();
    previousLeftPulseUs = 0;
    previousRightPulseUs = 0;
}

EncoderCounts encoderReadCounts()
{
    EncoderCounts counts;

    // Bảo vệ dữ liệu khi đọc từ chương trình chính
    portENTER_CRITICAL(&encoderMux);
    counts.left = leftCount;
    counts.right = rightCount;
    portEXIT_CRITICAL(&encoderMux);

    return counts;
}

// Dùng khoảng thời gian giữa các cạnh thực tế để giảm lượng tử hóa ở tốc độ thấp.
// Khi vừa bắt đầu quay sau lúc dừng, dùng khoảng lấy mẫu cho mẫu đầu tiên.
static float calculateRpm(int64_t delta, unsigned long pulseUs,
                          unsigned long previousPulseUs, unsigned long nowUs,
                          unsigned long elapsedMs, float previousRpm)
{
    const unsigned long timeoutUs =
        static_cast<unsigned long>(ENCODER_ZERO_TIMEOUT_MS) * 1000UL;

    if (pulseUs == previousPulseUs)
    {
        return nowUs - pulseUs >= timeoutUs ? 0.0f : previousRpm;
    }

    unsigned long elapsedUs = elapsedMs * 1000UL;
    if (previousPulseUs != 0 && nowUs - previousPulseUs < timeoutUs)
    {
        elapsedUs = pulseUs - previousPulseUs;
    }
    if (elapsedUs == 0)
    {
        return previousRpm;
    }

    return static_cast<float>(delta) * 60000000.0f /
        (static_cast<float>(ENCODER_COUNTS_PER_REVOLUTION) * elapsedUs);
}

bool encoderUpdate()
{
    const unsigned long currentTimeMs = millis();
    const unsigned long elapsedMs = currentTimeMs - previousSampleTimeMs;

    if (elapsedMs < static_cast<unsigned long>(ENCODER_SAMPLE_INTERVAL_MS))
    {
        return false;
    }

    EncoderCounts counts;
    unsigned long leftPulseUs, rightPulseUs, nowUs;
    // Đọc số đếm và thời điểm cạnh tương ứng trong cùng vùng bảo vệ.
    portENTER_CRITICAL(&encoderMux);
    counts.left = leftCount;
    counts.right = rightCount;
    leftPulseUs = leftLastPulseUs;
    rightPulseUs = rightLastPulseUs;
    nowUs = micros();
    portEXIT_CRITICAL(&encoderMux);

    // Mở rộng kiểu trước khi tính chênh lệch số đếm
    const int64_t leftDelta =
        static_cast<int64_t>(counts.left) - previousCounts.left;
    const int64_t rightDelta =
        static_cast<int64_t>(counts.right) - previousCounts.right;

    currentRpm.left = calculateRpm(leftDelta, leftPulseUs, previousLeftPulseUs,
                                   nowUs, elapsedMs, currentRpm.left);
    currentRpm.right = calculateRpm(rightDelta, rightPulseUs, previousRightPulseUs,
                                    nowUs, elapsedMs, currentRpm.right);

    previousCounts = counts;
    previousSampleTimeMs = currentTimeMs;
    previousLeftPulseUs = leftPulseUs;
    previousRightPulseUs = rightPulseUs;
    return true;
}

EncoderRpm encoderReadRpm()
{
    return currentRpm;
}
