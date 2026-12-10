#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <vector>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
struct FakeSerial {
    std::deque<uint8_t> input;
    std::vector<uint8_t> output;
    std::vector<std::string> text;
    int baud=0;
    int txSpace=256;
    std::function<void(const char*)> observe;
    void begin(int value) { baud=value; }
    int available() { return input.size(); }
    int read() { if(observe)observe("uart.read");const auto value=input.front();input.pop_front();return value; }
    int availableForWrite() { if(observe)observe("uart.space");return txSpace; }
    size_t write(const uint8_t* data,size_t size) {output.insert(output.end(),data,data+size);if(observe)observe("uart.write");return size;}
    void println(const char* value) { text.emplace_back(value); }
    template<typename... Args> void printf(const char*,Args...) {}
    template<typename T> void print(const T&) {}
};
extern FakeSerial Serial;
unsigned long millis();
void pinMode(int,int);
void digitalWrite(int,int);
void ledcWrite(int,int);
bool ledcAttach(int,int,int);
template<typename T> T constrain(T value,T minimum,T maximum) {
    return std::max(minimum,std::min(value,maximum));
}
