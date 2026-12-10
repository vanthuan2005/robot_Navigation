#pragma once

// Dữ liệu vòng điều khiển để main hiển thị mà không tính toán chi tiết.
struct WheelSpeedState
{
    float leftTargetRpm;
    float rightTargetRpm;
    float leftMeasuredRpm;
    float rightMeasuredRpm;
    int leftPwm;
    int rightPwm;
    bool fault;
};

// Bộ điều phối PI hai bánh dùng chung cho PS3 và AUTO.
bool speedControlInit();
void speedControlSetTargets(float leftRpm, float rightRpm);
void speedControlStop();
void speedControlUpdate();
bool speedControlClearFault();
WheelSpeedState speedControlRead();

