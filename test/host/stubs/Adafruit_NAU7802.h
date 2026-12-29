/* Simulated two channel force sensor, see test_force.cpp */
#pragma once
#include <Arduino.h>
#include <Wire.h>

enum NAU7802_Channel { NAU7802_CHANNEL1, NAU7802_CHANNEL2 };
enum { NAU7802_3V0, NAU7802_GAIN_128, NAU7802_RATE_320SPS, NAU7802_CAP_OFF, NAU7802_CALMOD_INTERNAL };

class Adafruit_NAU7802 {
public:
  bool begin(TwoWire *) { return true; }
  void setLDO(int) {}
  void setGain(int) {}
  void setRate(int) {}
  void setPGACap(int) {}
  bool calibrate(int) { return true; }
  bool available();
  int32_t read();
  bool setChannel(NAU7802_Channel channel);
};
