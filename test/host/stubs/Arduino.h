/*
  Minimal replacement of the Arduino core for running the firmware logic on a PC, see test/host/simulator.cpp
*/
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include <ctype.h>
#include <math.h>
#include <deque>
#include <string>
#include <algorithm>
#include <type_traits>

typedef uint8_t byte;
typedef bool boolean;
typedef unsigned int uint;
typedef struct alarm_pool alarm_pool_t;
typedef int32_t alarm_id_t;
typedef int64_t (*alarm_callback_t)(alarm_id_t id, void *user_data);
alarm_id_t alarm_pool_add_alarm_in_us(alarm_pool_t *, uint64_t us, alarm_callback_t callback, void *user_data, bool);   // see simulator.cpp
bool alarm_pool_cancel_alarm(alarm_pool_t *, alarm_id_t id);
struct repeating_timer { void *user_data; };     // audio playback is not simulated
inline bool alarm_pool_add_repeating_timer_us(alarm_pool_t *, int64_t, bool (*)(struct repeating_timer *), void *, struct repeating_timer *) { return false; }
inline bool cancel_repeating_timer(struct repeating_timer *) { return true; }
typedef int mutex_t;
inline void mutex_init(mutex_t *) {}
inline void mutex_enter_blocking(mutex_t *) {}
inline void mutex_exit(mutex_t *) {}
struct recursive_mutex_t { int count; };          // the file system checks this, see FS.h
inline void recursive_mutex_enter_blocking(recursive_mutex_t *m) { m->count++; }
inline void recursive_mutex_exit(recursive_mutex_t *m) { m->count--; }
extern recursive_mutex_t sensorAccessMutex;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define PROGMEM
#define F(x) x
#define DEC 10
#define HEX 16
using std::min;
using std::max;
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
inline long map(long v, long inMin, long inMax, long outMin, long outMax) { return (v - inMin) * (outMax - outMin) / (inMax - inMin) + outMin; }
#define A0 26
#define A1 27
#define A2 28

extern uint32_t simulatedTime;
extern int simulatedPins[64];
inline uint32_t millis() { return simulatedTime; }
inline uint32_t simulatedMicros = 0;     // additional microseconds, if needed
inline uint32_t micros() { return simulatedTime * 1000 + simulatedMicros; }
inline bool realTime = false;            // simulated time = real time, see "!serve"
inline void delay(uint32_t ms) { simulatedTime += ms; if (realTime) usleep(ms * 1000); }
inline void yield() {}
inline int digitalRead(int pin) { return simulatedPins[pin & 63]; }
inline void digitalWrite(int, int) {}
inline void pinMode(int, int) {}
inline void analogWrite(int, int) {}
inline void analogWriteFreq(uint32_t) {}
inline void analogWriteResolution(int) {}
inline void watchdog_reboot(uint32_t, uint32_t, uint32_t) { exit(0); }

class IPAddress {
  uint8_t bytes[4];
public:
  IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) : bytes{a, b, c, d} {}
  uint8_t operator[](int i) const { return bytes[i]; }
};

class String {
public:
  std::string s;
  String(const char *t = "") : s(t) {}
  String(const std::string &t) : s(t) {}
  explicit String(int n) : s(std::to_string(n)) {}
  const char *c_str() const { return s.c_str(); }
  unsigned length() const { return s.length(); }
  void trim() {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    s = (a == std::string::npos) ? "" : s.substr(a, b - a + 1);
  }
  String substring(unsigned from) const { return String(from < s.length() ? s.substr(from) : std::string()); }
  String substring(unsigned from, unsigned to) const { return String(from < s.length() ? s.substr(from, to - from) : std::string()); }
  bool equals(const char *t) const { return s == t; }
  int toInt() const { return atoi(s.c_str()); }
  int indexOf(const char *t) const { size_t p = s.find(t); return p == std::string::npos ? -1 : (int)p; }
  bool endsWith(const char *t) const { size_t n = strlen(t); return s.length() >= n && s.compare(s.length() - n, n, t) == 0; }
  bool startsWith(const char *t) const { return s.rfind(t, 0) == 0; }
  char operator[](unsigned i) const { return s[i]; }
  String &operator+=(const char *t) { s += t; return *this; }
  String &operator+=(const String &t) { s += t.s; return *this; }
  String &operator+=(char c) { s += c; return *this; }
  bool operator==(const char *t) const { return s == t; }
  bool operator!=(const char *t) const { return s != t; }
  friend String operator+(const String &a, const String &b) { return String(a.s + b.s); }
};

class Print {
public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t *b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
  size_t write(const char *t) { return write((const uint8_t *)t, strlen(t)); }
  size_t print(const char *t) { return write(t); }
  size_t print(const String &t) { return write(t.c_str()); }
  size_t print(char *t) { return write((const char *)t); }
  size_t print(char c) { return write((uint8_t)c); }
  template <class T> size_t print(T v, int base = DEC) {
    char t[40];
    if (std::is_floating_point<T>::value) snprintf(t, sizeof(t), "%.2f", (double)v);
    else snprintf(t, sizeof(t), base == HEX ? "%llX" : "%lld", (long long)v);
    return write(t);
  }
  size_t println() { return write("\r\n"); }
  template <class T> size_t println(T v) { return print(v) + println(); }
  template <class T> size_t println(T v, int base) { return print(v, base) + println(); }
};

class Stream : public Print {
public:
  virtual int available() { return 0; }
  virtual int read() { return -1; }
  virtual int peek() { return -1; }
  size_t readBytes(uint8_t *b, size_t size) { size_t n = 0; for (int c; n < size && (c = read()) >= 0;) b[n++] = c; return n; }
  virtual void flush() {}
  String readString() { return readStringUntil(0); }
  void setTimeout(unsigned long) {}
  String readStringUntil(char end) {
    std::string t;
    for (int c; (c = read()) >= 0 && c != end;) t += (char)c;
    return String(t);
  }
};

class SerialStub : public Stream {
public:
  size_t write(uint8_t c) override { return fputc(c, stdout) != EOF; }
  using Print::write;
  void begin(long) {}
  void flush() override { fflush(stdout); }
  bool polled = false;                                      // by the main loop
  std::deque<uint8_t> input;                                // only used for binary data, commands: see receiveCommands()
  bool connected = true;                                    // the PC has opened the port
  explicit operator bool() const { return connected; }
  int available() override {
    if (!input.empty()) return input.size();
    if (!polled) simulatedTime++;                           // time passes while waiting for data
    return 0;
  }
  int read() override { if (input.empty()) return -1; int c = input.front(); input.pop_front(); return c; }
};
extern SerialStub Serial;

[[maybe_unused]] static struct { struct { void push(int) {} void push_nb(int) {} } fifo; void restart() {} } rp2040;
typedef struct { uint16_t idVendor, idProduct; } tusb_desc_device_t;
inline uint8_t const *tud_descriptor_device_cb() { static tusb_desc_device_t d = {0x2E8A, 0xF10F}; return (uint8_t const *)&d; }
