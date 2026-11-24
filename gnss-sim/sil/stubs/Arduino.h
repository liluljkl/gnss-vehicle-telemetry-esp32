// Minimal Arduino API for running src/main.cpp on a PC.
// Time is virtual and advanced by the harness (sil_main.cpp).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>

#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define INPUT 0x01
#define OUTPUT 0x03
#define INPUT_PULLUP 0x05
#define SERIAL_8N1 0x800001c
#define PI 3.1415926535897932384626433832795
#define DEG_TO_RAD 0.017453292519943295769236907684886

using std::max;
using std::min;

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
inline void yield() {}

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin);
inline void neopixelWrite(uint8_t, uint8_t, uint8_t, uint8_t) {}

class String {
 public:
  String() = default;
  String(const char* text) : s_(text ? text : "") {}
  String(const std::string& text) : s_(text) {}
  String(int value) : s_(std::to_string(value)) {}
  String(unsigned int value) : s_(std::to_string(value)) {}
  String(long value) : s_(std::to_string(value)) {}
  String(unsigned long value) : s_(std::to_string(value)) {}
  String(unsigned char value) : s_(std::to_string(value)) {}
  String(float value, unsigned char decimals = 2) : String((double)value, decimals) {}
  String(double value, unsigned char decimals = 2) {
    char buf[64];
    snprintf(buf, sizeof(buf), "%.*f", decimals, value);
    s_ = buf;
  }

  const char* c_str() const { return s_.c_str(); }
  unsigned int length() const { return s_.size(); }
  bool startsWith(const char* prefix) const { return s_.rfind(prefix, 0) == 0; }
  String substring(unsigned int from) const {
    return from >= s_.size() ? String() : String(s_.substr(from));
  }
  float toFloat() const { return (float)atof(s_.c_str()); }
  long toInt() const { return atol(s_.c_str()); }
  void trim() {
    const char* ws = " \t\r\n";
    size_t first = s_.find_first_not_of(ws);
    if (first == std::string::npos) { s_.clear(); return; }
    s_ = s_.substr(first, s_.find_last_not_of(ws) - first + 1);
  }

  String& operator+=(const String& other) { s_ += other.s_; return *this; }
  String& operator+=(const char* other) { s_ += other; return *this; }
  bool operator==(const char* other) const { return s_ == other; }

  friend String operator+(const String& a, const String& b) { return String(a.s_ + b.s_); }
  friend String operator+(const String& a, const char* b) { return String(a.s_ + b); }
  friend String operator+(const char* a, const String& b) { return String(a + b.s_); }

 private:
  std::string s_;
};

// Serial collects text and hands complete lines to the harness.
// The GNSS serial port is fed with receiver bytes by the harness.
class HardwareSerial {
 public:
  void begin(unsigned long, uint32_t = SERIAL_8N1, int8_t = -1, int8_t = -1) {}
  int available() { return (int)rx_.size(); }
  int read() {
    if (rx_.empty()) return -1;
    int value = rx_.front();
    rx_.pop_front();
    return value;
  }
  void feed(const uint8_t* data, size_t length) { rx_.insert(rx_.end(), data, data + length); }

  void print(const String& text) { write(text.c_str()); }
  void println(const String& text) { write(text.c_str()); write("\n"); }
  void println() { write("\n"); }
  void printf(const char* format, ...) {
    char buf[512];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    write(buf);
  }

 private:
  void write(const char* text);
  std::deque<uint8_t> rx_;
  std::string line_;
};

extern HardwareSerial Serial;
extern HardwareSerial Serial2;
