/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: btmodule.cpp - exchanges messages with the ESP32 Bluetooth module of the FlipMouse

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#ifdef FLIPMOUSE

#include "btmodule.h"
#include "accesspoint.h"
#include "aux_serial.h"
#include "bluetooth.h"
#include "console.h"
#include "display.h"
#include "gpio.h"
#include "input/sources.h"
#include "blejoystick.h"
#include "pairings.h"
#include "parser.h"
#include "reporting.h"
#include "tone.h"
#include "webserver.h"

#define LINE_SIZE        4096          // the longest line is the list of paired devices
#define COMMANDS_SIZE    2048          // commands of the web GUI
#define POLL_INTERVAL    2000          // connection state (ms)
#define VERSION_INTERVAL  300          // until the module has answered (ms)
#define VERSION_TIMEOUT  6000          // the module does not answer at all (ms)
#define ANSWER_TIMEOUT   2700          // a little bit less than the timeout of the web GUI (ms)
#define RESTART_DELAY     300          // until the answer of AT BJ was sent (ms)
#define START_DELAY      1500          // Wi-Fi after the startup melody (ms)
#define MAX_REQUESTS        8
#define PASS_START_TIME 20000          // direct connection with USB: time for starting the program on the PC (ms)
#define PASS_CLOSED_TIME 3000          // it has closed the connection. It can be interrupted for a moment, e.g. for opening it again (ms)
#define PASS_IDLE_TIME  60000          // no data. Deleting the old firmware takes up to half a minute (ms)

enum AnswerType { ANSWER_OK, ANSWER_LIST, ANSWER_SELECT, ANSWER_STATE, ANSWER_LOG, ANSWER_JOYSTICK };   // ANSWER_SELECT: list, see selectHost()

/** Commands which were not answered yet. The module answers in the same order. */
static struct Request {
  enum AnswerType type;
  uint8_t ports;                       // connections which receive the answer, see console.h. 0: only used here
  uint32_t time;
} requests[MAX_REQUESTS];
static uint8_t requestCount = 0;

static char line[LINE_SIZE];           // which is currently received
static uint16_t lineLength = 0;

static uint16_t version = 0;           // of the firmware of the module, e.g. 5 for v0.5.0. 0: unknown
static uint32_t restartTime = 0, pollTime = 0;
static bool polled = false;

static bool btConnected = false, btConnectedNow = false;
static bool wifiActive = false;
static bool joystickApplied = true;    // the module uses the stored setting
static bool joystickRestart = false;   // it has to be restarted for that
static uint32_t joystickStoredTime = 0;
static bool startRequested = false;    // by button 1
static uint32_t startRequestTime = 0;


//
//  Web GUI, see webserver.h
//

static bool webActive = false;
static bool webLineOpen = false;       // the line for the web GUI is not complete yet
static char webCommands[COMMANDS_SIZE];
static uint16_t webStart = 0, webCount = 0;

bool webConnected() { return webActive; }
int webAvailable() { return webCount; }
int webPeek() { return webCount ? (uint8_t)webCommands[webStart] : -1; }

int webRead()
{
  int c = webPeek();
  if (c >= 0) {
    webStart = (webStart + 1) % COMMANDS_SIZE;
    webCount--;
  }
  return c;
}

void webWrite(const uint8_t *data, size_t length)
{
  if (!webActive) return;
  while (length) {
    const uint8_t *end = (const uint8_t *)memchr(data, '\n', length);
    size_t part = end ? end - data + 1 : length;
    if (!webLineOpen) Serial_AUX.write("$WT ");
    Serial_AUX.write(data, part);
    webLineOpen = !end;
    data += part;
    length -= part;
  }
}

bool webReadyForReport() { return webActive && Serial_AUX.idle(); }

void beginBTModuleMessage()
{
  if (webLineOpen) Serial_AUX.write('\n');
  webLineOpen = false;
}

/** Reports and incomplete commands are not meant for the next connection */
static void setWebActive(bool active)
{
  beginBTModuleMessage();
  webActive = active;
  webCount = 0;
  reportPorts &= ~PORT_MASK(PORT_WEB);
  resetParser(PORT_WEB);
}

static void receiveWebCommand(const char *command, uint16_t length)
{
  if (!webActive) return;
  for (uint16_t i = 0; i <= length; i++) {        // (there is enough space, see updateBTModule)
    webCommands[(webStart + webCount) % COMMANDS_SIZE] = (i < length) ? command[i] : '\n';
    webCount++;
  }
}


//
//  Commands for the module and their answers
//

static void sendCommand(const char *name, const char *parameter)
{
  beginBTModuleMessage();
  Serial_AUX.print(name);
  Serial_AUX.print(parameter);
  Serial_AUX.print("\n");
}

static void request(const char *name, const char *parameter, enum AnswerType type, uint8_t ports)
{
  if (requestCount >= MAX_REQUESTS) {
    if (ports) console.println("E: Bluetooth module is busy");
    return;
  }
  requests[requestCount++] = {type, ports, millis()};
  sendCommand(name, parameter);
}

static void printTo(uint8_t ports, const char *text)
{
  if (!ports) return;
  uint8_t former = console.select(ports);
  console.println(text);
  console.select(former);
}

static void removeRequest(uint8_t number)
{
  requestCount--;
  for (uint8_t i = number; i < requestCount; i++) requests[i] = requests[i + 1];
}

static bool startsWith(const char *text, const char *start) { return !strncmp(text, start, strlen(start)); }

static bool isAnswer(enum AnswerType type, const char *text)
{
  if (startsWith(text, "E:") || !strcmp(text, "?")) return true;
  switch (type) {
    case ANSWER_SELECT:
    case ANSWER_LIST:  return startsWith(text, "{\"devices\"");
    case ANSWER_STATE: return startsWith(text, "{\"wifi\"");
    case ANSWER_JOYSTICK: return startsWith(text, "JS:");
    case ANSWER_LOG:   return isdigit((uint8_t)text[0]) || !strcmp(text, "OK");
    default:           return !strcmp(text, "OK");
  }
}

static char selectedName[64];          // name or address of the host which will be selected, empty: next one

/** Selects a connected host. If there is no preferred one, all of them receive the actions, and the first one is selected as next.
    @param list  answer to $BP list. Names don't contain quotation marks */
static void selectHost(const char *list)
{
  static const char ADDRESS[] = "{\"address\":\"", NAME[] = "\"name\":\"";
  char first[16] = "", next[16] = "", found[16] = "";
  uint8_t activeCount = 0;
  bool known = false, afterActive = false;
  for (const char *host = strstr(list, ADDRESS); host; host = strstr(host, ADDRESS)) {
    host += strlen(ADDRESS);
    const char *name = strstr(host, NAME);
    if (!name) break;
    name += strlen(NAME);
    size_t nameLength = strcspn(name, "\"");
    char address[16], state[120];                  // state: everything after the name
    snprintf(address, sizeof(address), "%.*s", (int)strcspn(host, "\""), host);
    snprintf(state, sizeof(state), "%.*s", (int)strcspn(name + nameLength, "}"), name + nameLength);
    host = name + nameLength;
    while (nameLength && (*name == ' ')) { name++; nameLength--; }

    bool wanted = *selectedName && (!strcmp(selectedName, address) || ((strlen(selectedName) == nameLength) && !strncmp(selectedName, name, nameLength)));
    known = known || wanted;
    if (!strstr(state, "\"connected\":true") || !strstr(state, "\"stored\":true")) continue;
    bool active = strstr(state, "\"active\":true");
    if (wanted && !*found) strcpy(found, address);
    if (!*first) strcpy(first, address);
    if (afterActive && !*next) strcpy(next, address);
    if (active) {
      activeCount++;
      afterActive = true;
    }
  }
  if (!*selectedName) strcpy(found, ((activeCount == 1) && *next) ? next : first);
  if (!*found) {
    console.println((*selectedName && !known) ? "E: not found" : "E: not connected");
    return;
  }
  char command[32];
  snprintf(command, sizeof(command), "prefer %s", found);
  request("$BP ", command, ANSWER_OK, console.selected());
}

/** @return true if the line was the answer to a request */
static bool processAnswer(const char *text)
{
  for (uint8_t i = 0; i < requestCount; i++) {
    if (!isAnswer(requests[i].type, text)) continue;
    uint8_t ports = requests[i].ports;
    enum AnswerType type = requests[i].type;
    if ((type == ANSWER_SELECT) && (text[0] == '{')) {
      removeRequest(i);
      uint8_t former = console.select(ports);
      selectHost(text);
      console.select(former);
      return true;
    }
    if (isdigit((uint8_t)text[0])) requests[i].time = millis();     // more lines will follow
    else removeRequest(i);
    if ((type == ANSWER_JOYSTICK) && startsWith(text, "JS:")) {
      joystickRestart = true;
      text = "OK";
    }
    printTo(ports, text);
    return true;
  }
  return false;
}

static void checkTimeouts(uint32_t now)
{
  while (requestCount && (now - requests[0].time >= ANSWER_TIMEOUT)) {
    uint8_t ports = requests[0].ports;
    removeRequest(0);
    printTo(ports, "E: no answer of the Bluetooth module");
  }
}

/** Prints an error message if the module does not support the command */
static bool checkModule()
{
  if (btModuleHasWifi()) return true;
  console.println(version ? "E: firmware of the Bluetooth module is too old" : "E: Bluetooth module is not ready");
  return false;
}

void pairingCommand(const char *parameter)
{
  if (!checkModule()) return;
  while (*parameter == ' ') parameter++;
  enum AnswerType type = ANSWER_OK;
  if (!*parameter || !strcasecmp(parameter, "list")) type = ANSWER_LIST;
  else if (!strcasecmp(parameter, "log")) type = ANSWER_LOG;
  request("$BP ", parameter, type, console.selected());
}

static void requestHosts(const char *name)
{
  if (!checkModule()) return;
  for (uint8_t i = 0; i < requestCount; i++) {
    if (requests[i].type != ANSWER_SELECT) continue;
    console.println("E: Bluetooth module is busy");
    return;
  }
  strcpy(selectedName, name);
  request("$BP ", "list", ANSWER_SELECT, console.selected());
}

void activateNextHost() { requestHosts(""); }

void activateHost(const char *name)
{
  while (*name == ' ') name++;
  if (!*name || (strlen(name) >= sizeof(selectedName))) console.println("E: not found");
  else requestHosts(name);
}

void performAccessPointCommand(const char *parameter)
{
  if (!checkModule()) return;
  while (*parameter == ' ') parameter++;
  if (!*parameter) parameter = wifiActive ? "off" : "on";
  enum AnswerType type = ANSWER_OK;
  if (!strcasecmp(parameter, "off")) {
    console.println("OK");                         // before the connection is closed
    request("$WF ", parameter, type, 0);
    return;
  }
  if (!strcasecmp(parameter, "state")) type = ANSWER_STATE;
  else if (!strcasecmp(parameter, "log")) type = ANSWER_LOG;
  request("$WF ", parameter, type, console.selected());
}


//
//  Joystick via Bluetooth, see blejoystick.h
//

void changeBleJoystick(bool enabled)
{
  if (checkModule()) request("$JP", enabled ? "1" : "0", ANSWER_JOYSTICK, console.selected());
}

bool bleJoystickApplied() { return joystickApplied; }

/** The module has stored the setting. It is also possible that the user has sent this command with AT BC */
static void joystickStored(bool enabled)
{
  storeBleJoystick(enabled);
  joystickApplied = false;
  joystickStoredTime = millis();
}

/** The module uses the setting after a restart, but the user might be connected via Wi-Fi */
static void updateBleJoystick(uint32_t now)
{
  if (joystickRestart && !wifiActive && !requestCount && (now - joystickStoredTime >= RESTART_DELAY)) restartBTModule();
}


//
//  Messages of the module
//

static void setWifiActive(bool active)
{
  if (active == wifiActive) return;
  wifiActive = active;
  makeTone(TONE_WIFI, active);
  if (!active) {
    setWebActive(false);
    displayUpdate();
  }
}

/** @param state  answer to $WF state. It is also requested periodically, because a restart of the module would not be noticed otherwise */
static void processWifiState(const char *state)
{
  bool wasActive = wifiActive;
  setWifiActive(strstr(state, "\"wifi\":true") != NULL);
  if (!strstr(state, "\"connected\":true") && webActive) setWebActive(false);
  const char *name = strstr(state, "\"name\":\"");
  if (!name || !wifiActive || wasActive) return;
  static char text[33];                            // the display uses it later on
  snprintf(text, sizeof(text), "%.*s", (int)strcspn(name + 8, "\""), name + 8);
  displayMessage(text);
}

static void processLine()
{
  const char *text = line;
  if (startsWith(text, "WEB:")) { receiveWebCommand(text + 4, lineLength - 4); return; }
  if (!strcmp(text, "WIFI:connected")) { setWebActive(true); return; }
  if (!strcmp(text, "WIFI:disconnected")) { setWebActive(false); return; }
  if (!strcmp(text, "WIFI:off")) { setWifiActive(false); return; }
  if (!strcmp(text, "WIFI:on")) { request("$WF ", "state", ANSWER_STATE, 0); return; }     // contains the name of the network

  if (startsWith(text, "{\"wifi\"")) processWifiState(text);
  if (startsWith(text, "ESP32miniBT_v")) {
    unsigned major = 0, minor = 0;
    bool requested = !version;
    if (sscanf(text + 13, "%u.%u", &major, &minor) == 2) version = max(1u, major * 100 + minor);
    if (requested) return;
  }
  if (startsWith(text, "JS:")) joystickStored(text[3] == '1');
  if (strstr(text, "CONNECTED:")) btConnected = btConnectedNow = true;
  if (!processAnswer(text)) Serial.println(text);
}

void restartedBTModule()
{
  setWifiActive(false);
  setWebActive(false);
  btConnected = btConnectedNow = false;
  requestCount = 0;
  lineLength = 0;
  version = 0;
  polled = false;
  joystickRestart = false;
  joystickApplied = true;
  restartTime = pollTime = millis();
}

bool btModuleReady() { return version || (millis() - restartTime >= VERSION_TIMEOUT); }
bool btModuleHasWifi() { return version >= 5; }

/** The states can change at any time */
static void poll(uint32_t now)
{
  if (!version) {
    if (now - pollTime < (btModuleReady() ? POLL_INTERVAL : VERSION_INTERVAL)) return;
    pollTime = now;
    sendCommand("$ID", "");
    return;
  }
  if (polled && (now - pollTime < POLL_INTERVAL)) return;
  pollTime = now;
  if (polled) btConnected = btConnectedNow;       // there was no answer since the last time: not connected any more
  btConnectedNow = false;
  polled = true;
  sendCommand("$GC", "");
  if (wifiActive) request("$WF ", "state", ANSWER_STATE, 0);
}

//
//  Direct connection between USB and the module
//

static uint32_t passDataTime = 0, passOpenTime = 0;
static bool passUsed = false;          // the program on the PC has already sent data

void startBTModulePassThrough()
{
  while (Serial.available()) Serial.read();
  while (Serial_AUX.available()) Serial_AUX.read();
  passUsed = false;
  passDataTime = passOpenTime = millis();
}

bool passThroughBTModule()
{
  uint8_t data[256];
  uint32_t now = millis();
  size_t length = 0;
  while (length < sizeof(data) && Serial.available()) data[length++] = Serial.read();
  if (length) {
    Serial_AUX.write(data, length);
    passUsed = true;
    passDataTime = now;
  }
  length = 0;
  while (length < sizeof(data) && Serial_AUX.available()) data[length++] = Serial_AUX.read();
  if (length) {
    Serial.write(data, length);
    passDataTime = now;
  }
  if (Serial) passOpenTime = now;
  return (now - passOpenTime < (passUsed ? PASS_CLOSED_TIME : PASS_START_TIME)) && (now - passDataTime < PASS_IDLE_TIME);
}

void updateBTModule()
{
  uint32_t now = millis();
  // remaining data are processed later if there is not enough space for another command
  while ((webCount < COMMANDS_SIZE - WORKINGMEM_SIZE) && Serial_AUX.available()) {
    char c = Serial_AUX.read();
    if (!c || (c == '\r')) continue;               // (older versions of the module also send zero bytes)
    if (c != '\n') {
      line[lineLength++] = c;
      if (lineLength < LINE_SIZE - 1) continue;
      line[lineLength] = 0;                        // no message of the module
      Serial.print(line);
      lineLength = 0;
      continue;
    }
    line[lineLength] = 0;
    if ((lineLength >= WORKINGMEM_SIZE) && startsWith(line, "WEB:")) lineLength = 0;     // damaged
    if (lineLength) processLine();
    lineLength = 0;
  }
  checkTimeouts(now);
  updateBleJoystick(now);
  poll(now);
}

bool isBluetoothConnected() { return btConnected; }


//
//  Wi-Fi access point, see accesspoint.h
//

bool accessPointActive() { return wifiActive; }

void stopAccessPoint()
{
  if (wifiActive) request("$WF ", "off", ANSWER_OK, 0);
}

void checkAccessPointButton()
{
  startRequested = apPoweredOn() && (digitalRead(input_map[0]) == LOW);
  startRequestTime = millis();
  if (startRequested) ignoreFirstButton();         // its action is not performed this time
}

void updateAccessPoint(uint32_t now)
{
  if (!startRequested || (now - startRequestTime < START_DELAY) || !btModuleReady()) return;
  startRequested = false;
  if (btModuleHasWifi()) request("$WF ", "on", ANSWER_OK, 0);
}

#endif
