/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: accesspoint.cpp - Wi-Fi access point for configuring the device without USB connection

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#ifndef FLIPMOUSE

#include "accesspoint.h"
#include "webserver.h"
#include "dns.h"
#include "console.h"
#include "display.h"
#include "gpio.h"
#include "input/sources.h"
#include "tone.h"

#define WEBSERVER_PORT 80
#define START_DELAY    1500           // after the startup melody

static bool active = false;
static uint32_t lastUse = 0;          // time of the start or of the last connection
static bool startRequested = false;   // by button 1
static uint32_t requestTime = 0;

static const char *networkName()
{
  static char name[33];
  snprintf(name, sizeof(name), "%s-%04X", moduleName, apDeviceNumber());
  return name;
}

static const char *addressText()
{
  static const uint8_t address[4] = {ACCESSPOINT_ADDRESS};
  static char text[16];
  snprintf(text, sizeof(text), "%d.%d.%d.%d", address[0], address[1], address[2], address[3]);
  return text;
}

static bool startAccessPoint()
{
  if (active) return true;
  IPAddress portalAddress(PORTAL_ADDRESS);
  if (!apStart(networkName(), IPAddress(ACCESSPOINT_ADDRESS), portalAddress)) return false;
  startDns(portalAddress);
  startWebServer(WEBSERVER_PORT, addressText());
  webLog("Wi-Fi on");
  active = true;
  lastUse = millis();
  makeTone(TONE_WIFI, 1);
  displayMessage((char *)networkName());
  return true;
}

void stopAccessPoint()
{
  if (!active) return;
  active = false;
  stopWebServer();
  stopDns();
  apStop();
  webLog("Wi-Fi off");
  makeTone(TONE_WIFI, 0);
  displayUpdate();
}

bool accessPointActive() { return active; }

void checkAccessPointButton()
{
  startRequested = apPoweredOn() && (digitalRead(input_map[0]) == LOW);
  requestTime = millis();
  if (startRequested) ignoreFirstButton();      // its action is not performed this time
}

void updateAccessPoint(uint32_t now)
{
  if (startRequested && (now - requestTime >= START_DELAY)) {
    startRequested = false;
    startAccessPoint();
    return;         // takes some time: "now" is older than lastUse
  }
  if (!active) return;
  apUpdate();
  updateDns();
  if (webConnected()) lastUse = now;
  if (now - lastUse >= ACCESSPOINT_TIMEOUT) stopAccessPoint();
}

static void printState()
{
  uint32_t remaining = active ? (ACCESSPOINT_TIMEOUT - min((uint32_t)(millis() - lastUse), (uint32_t)ACCESSPOINT_TIMEOUT)) / 1000 : 0;
  console.print("{\"wifi\":"); console.print(active ? "true" : "false");
  console.print(",\"name\":\""); console.print(networkName());
  console.print("\",\"address\":\"http://"); console.print(addressText());
  console.print("\",\"connected\":"); console.print(webConnected() ? "true" : "false");
  console.print(",\"timeout\":"); console.print(remaining);
  console.println("}");
}

void performAccessPointCommand(const char *parameter)
{
  while (*parameter == ' ') parameter++;
  if (!strcasecmp(parameter, "state")) printState();
  else if (!strcasecmp(parameter, "log")) { printWebLog(&console); console.println("OK"); }
  else if (!strcasecmp(parameter, "on") || (!*parameter && !active)) {
    console.println(startAccessPoint() ? "OK" : "E: Wi-Fi not available");
  }
  else if (!strcasecmp(parameter, "off") || !*parameter) {
    console.println("OK");       // before the connection is closed
    stopAccessPoint();
  }
  else console.println("?");
}

#endif
