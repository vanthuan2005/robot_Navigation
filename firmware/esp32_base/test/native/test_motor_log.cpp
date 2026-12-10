// Exercise real motor initialization, success/failure, without GPIO hardware.
#include <cassert>
#include <map>
#include "Arduino.h"
#include "config.h"
#include "motor.h"
FakeSerial Serial;
static bool attachReady=false;
static std::map<int,int> levels,pwm;
void pinMode(int,int) {}
void digitalWrite(int pin,int value) {levels[pin]=value;}
void ledcWrite(int pin,int value) {pwm[pin]=value;}
bool ledcAttach(int,int,int) {return attachReady;}
int main() {
    motorInit();motorSetSpeed(30,30);
    assert(Serial.text.empty() && levels[L_R_EN]==LOW && levels[R_R_EN]==LOW);
    attachReady=true;motorInit();
    assert(Serial.text.empty());
    motorSetSpeed(60,-75);
    assert(levels[L_R_EN]==HIGH && levels[R_R_EN]==HIGH);
    assert(pwm[L_LPWM]==60 && pwm[L_RPWM]==0);
    assert(pwm[R_LPWM]==0 && pwm[R_RPWM]==75);
    motorStop();
    assert(levels[L_R_EN]==LOW && levels[L_L_EN]==LOW);
    assert(levels[R_R_EN]==LOW && levels[R_L_EN]==LOW);
    assert(pwm[L_LPWM]==0 && pwm[L_RPWM]==0 && pwm[R_LPWM]==0 && pwm[R_RPWM]==0);
}
