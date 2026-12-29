/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: dns.cpp - name server of the Wi-Fi access point

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include <Arduino.h>
#ifndef FLIPMOUSE

#include "dns.h"
#include <WiFi.h>
#include <WiFiUdp.h>

#define DNS_PORT          53
#define DNS_HEADER_LENGTH 12
#define MAX_PACKET_LENGTH 512
#define MAX_PACKETS       4        // per update
#define VALID_TIME        10       // seconds. Short, so that the real addresses are used again after leaving our network
#define TYPE_A            1
#define TYPE_ANY          255

static WiFiUDP udp;
static bool running = false;
static uint8_t ownAddress[4];

uint16_t createDnsAnswer(uint8_t *data, uint16_t length, uint16_t size, const uint8_t address[4])
{
  if ((length < DNS_HEADER_LENGTH) || (data[2] & 0xf8) || data[4] || (data[5] != 1)) return 0;   // only normal requests for one name
  uint16_t end = DNS_HEADER_LENGTH;
  while ((end < length) && data[end]) {
    if (data[end] > 63) return 0;
    end += data[end] + 1;
  }
  end += 5;                                   // end of the name, type and class
  if (end > length) return 0;
  uint16_t type = (data[end - 4] << 8) | data[end - 3];

  // other types, e.g. IPv6 addresses: the name exists, but has no such address. (An error would mean that it doesn't exist at all)
  bool known = (type == TYPE_A) || (type == TYPE_ANY);
  data[2] = 0x84 | (data[2] & 1);             // answer, authoritative; recursion desired: copied
  data[3] = 0x80;                             // recursion available, no error
  memset(data + 6, 0, 6);                     // additional records of the request are not copied
  if (!known) return end;

  const uint8_t answer[] = {0xc0, DNS_HEADER_LENGTH, 0, TYPE_A, 0, 1, 0, 0, 0, VALID_TIME, 0, 4, address[0], address[1], address[2], address[3]};
  if (end + sizeof(answer) > size) return 0;
  data[7] = 1;
  memcpy(data + end, answer, sizeof(answer));
  return end + sizeof(answer);
}

void startDns(IPAddress address)
{
  for (int i = 0; i < 4; i++) ownAddress[i] = address[i];
  running = udp.begin(DNS_PORT);
}

void stopDns()
{
  if (running) udp.stop();
  running = false;
}

void updateDns()
{
  uint8_t data[MAX_PACKET_LENGTH];
  for (int i = 0; running && (i < MAX_PACKETS); i++) {
    int length = udp.parsePacket();
    if (length <= 0) return;
    length = udp.read(data, sizeof(data));
    length = (length > 0) ? createDnsAnswer(data, length, sizeof(data), ownAddress) : 0;
    if (!length) continue;
    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.write(data, length);
    udp.endPacket();
  }
}

#endif
