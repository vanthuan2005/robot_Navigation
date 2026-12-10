#include "debug_log.h"

#include <Arduino.h>
#include <esp32-hal-alloc-bt-classic-mem.h>
#include <Ps3Controller.h>
#include "config.h"
#include "ps3_control.h"

namespace
{
portMUX_TYPE commandMux = portMUX_INITIALIZER_UNLOCKED;
bool connected = false;
bool locked = true;
bool hasPacket = false;
bool previousStart = false;
bool startPressedEvent = false;
bool emergencyEvent = false;
bool recordStartPressedEvent = false;
bool recordStopPressedEvent = false;
bool previousTriangle = false;
bool previousSquare = false;
bool up = false;
bool down = false;
bool left = false;
bool right = false;
unsigned long lastPacketMs = 0;

void onConnect()
{
    portENTER_CRITICAL(&commandMux);
    connected = true;
    locked = true;
    hasPacket = false;
    startPressedEvent = emergencyEvent = recordStartPressedEvent = recordStopPressedEvent = false;
    previousStart = false;
    previousTriangle = previousSquare = false;
    up = down = left = right = false;
    portEXIT_CRITICAL(&commandMux);
}

void onDisconnect()
{
    portENTER_CRITICAL(&commandMux);
    connected = false;
    locked = true;
    hasPacket = false;
    startPressedEvent = emergencyEvent = recordStartPressedEvent = recordStopPressedEvent = false;
    previousStart = false;
    previousTriangle = previousSquare = false;
    up = down = left = right = false;
    portEXIT_CRITICAL(&commandMux);
}

void onPacket()
{
    // Chỉ đọc nút số. Không đọc cần Analog hay lực nhấn nút.
    const auto buttons = Ps3.data.button;
    const unsigned long nowMs = millis();
    const bool neutral = !buttons.up && !buttons.down &&
                         !buttons.left && !buttons.right;

    portENTER_CRITICAL(&commandMux);
    if (connected)
    {
        const bool startPressed = buttons.start && !previousStart;
        const bool trianglePressed = buttons.triangle && !previousTriangle;
        const bool squarePressed = buttons.square && !previousSquare;
        const bool stale = hasPacket && nowMs - lastPacketMs >=
            static_cast<unsigned long>(PS3_PACKET_TIMEOUT_MS);
        if (startPressed)
        {
            startPressedEvent = true;
        }
        if (trianglePressed) recordStartPressedEvent = true;
        if (squarePressed) recordStopPressedEvent = true;
        if (buttons.cross) emergencyEvent = true;
        if (stale || buttons.cross)
        {
            locked = true;
        }
        // Nút × được ưu tiên hơn START. Sau lỗi cần một lần nhấn START mới.
        if (hasPacket && !stale && !buttons.cross && neutral &&
            buttons.start && !previousStart)
        {
            locked = false;
        }
        previousStart = buttons.start;
        previousTriangle = buttons.triangle;
        previousSquare = buttons.square;
        up = buttons.up;
        down = buttons.down;
        left = buttons.left;
        right = buttons.right;
        lastPacketMs = nowMs;
        hasPacket = true;
    }
    portEXIT_CRITICAL(&commandMux);
}
}

bool ps3ControlInit()
{
    onDisconnect();
    Ps3.attach(onPacket);
    Ps3.attachOnConnect(onConnect);
    Ps3.attachOnDisconnect(onDisconnect);
    if (!Ps3.begin())
    {
        ROBOT_PRINTLN("Loi khoi tao Bluetooth PS3. Dieu khien tay khong kha dung; AUTO dung permit UART.");
        return false;
    }
    ROBOT_PRINT("Dia chi Bluetooth ESP32 de ghep PS3: ");
    ROBOT_PRINTLN(Ps3.getAddress());
    ROBOT_PRINTLN("Ket noi xong: tha D-Pad, nhan START de mo khoa; nut X de dung.");
    return true;
}

void ps3ControlEmergencyStop()
{
    portENTER_CRITICAL(&commandMux);
    locked = true;
    portEXIT_CRITICAL(&commandMux);
}

Ps3DriveCommand ps3ControlRead()
{
    Ps3DriveCommand command = {0, 0, false, true};
    bool goUp, goDown, goLeft, goRight;

    portENTER_CRITICAL(&commandMux);
    const unsigned long nowMs = millis();
    const bool fresh = connected && hasPacket && nowMs - lastPacketMs <
        static_cast<unsigned long>(PS3_PACKET_TIMEOUT_MS);
    if (!fresh)
    {
        locked = true;
    }
    command.connected = connected && fresh;
    command.locked = locked;
    goUp = up;
    goDown = down;
    goLeft = left;
    goRight = right;
    command.manualRequested = up || down || left || right;
    portEXIT_CRITICAL(&commandMux);

    // Tổ hợp đối nghịch hoặc đang khóa không được phát lệnh chuyển động.
    if (!command.connected || command.locked ||
        (goUp && goDown) || (goLeft && goRight))
    {
        return command;
    }

    if (goUp)
    {
        command.leftRpm = goLeft ? DRIVE_INNER_RPM : DRIVE_MAX_RPM;
        command.rightRpm = goRight ? DRIVE_INNER_RPM : DRIVE_MAX_RPM;
    }
    else if (goDown)
    {
        // Khi lùi, đổi bánh chậm để chiều quay của robot đúng hướng rẽ.
        command.leftRpm = -(goRight ? DRIVE_INNER_RPM : DRIVE_MAX_RPM);
        command.rightRpm = -(goLeft ? DRIVE_INNER_RPM : DRIVE_MAX_RPM);
    }
    else if (goLeft)
    {
        command.leftRpm = -DRIVE_MAX_RPM;
        command.rightRpm = DRIVE_MAX_RPM;
    }
    else if (goRight)
    {
        command.leftRpm = DRIVE_MAX_RPM;
        command.rightRpm = -DRIVE_MAX_RPM;
    }
    return command;
}

bool ps3ControlTakeStartEvent()
{
    portENTER_CRITICAL(&commandMux);
    const bool event = startPressedEvent;
    startPressedEvent = false;
    portEXIT_CRITICAL(&commandMux);
    return event;
}

bool ps3ControlTakeRecordStartEvent()
{
    portENTER_CRITICAL(&commandMux);
    const bool event = recordStartPressedEvent;
    recordStartPressedEvent = false;
    portEXIT_CRITICAL(&commandMux);
    return event;
}

bool ps3ControlTakeRecordStopEvent()
{
    portENTER_CRITICAL(&commandMux);
    const bool event = recordStopPressedEvent;
    recordStopPressedEvent = false;
    portEXIT_CRITICAL(&commandMux);
    return event;
}

bool ps3ControlTakeEmergencyEvent()
{
    portENTER_CRITICAL(&commandMux);
    const bool event = emergencyEvent;
    emergencyEvent = false;
    portEXIT_CRITICAL(&commandMux);
    return event;
}
