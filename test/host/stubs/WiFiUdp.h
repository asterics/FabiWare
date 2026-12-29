// Not used by the simulator: the name server is tested by "!dns"
#pragma once
#include <Arduino.h>

class WiFiUDP {
public:
  uint8_t begin(uint16_t) { return 0; }
  void stop() {}
  int parsePacket() { return 0; }
  int read(uint8_t *, size_t) { return 0; }
  IPAddress remoteIP() { return IPAddress(0, 0, 0, 0); }
  uint16_t remotePort() { return 0; }
  int beginPacket(IPAddress, uint16_t) { return 0; }
  size_t write(const uint8_t *, size_t) { return 0; }
  int endPacket() { return 0; }
};
