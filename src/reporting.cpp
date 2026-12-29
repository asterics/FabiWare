/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: reporting.h - implementation of serial reports

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/  


#include "FabiWare.h"
#include "reporting.h"
#include "parser.h"
#include "sensors.h"
#include "actions.h"
#include "btmodule.h"
#include "input/sources.h"
#include "input/triggers.h"
#include <LittleFS.h>

/**
  static variables for report management
*/
uint8_t reportPorts = 0;

/** Selects the connections for a report as long as it exists. The report is skipped for connections which are still busy with former data. */
class ReportOutput {
public:
  ReportOutput()  { former = console.select(reportPorts & console.readyPorts()); }
  ~ReportOutput() { console.select(former); }
private:
  uint8_t former;
};

/**
   @name makehex
   @param uint32_t val
   @param char* str - the target string
   @return none
   translates an uint32 integer value into a hex value
   the hex value is stored into a zero-terminated string (str)
   (with leading zeros, starting with "0x", eg. "0x00ACAB")
*/
void makehex(uint32_t val, char* str) {
  str[0] = '0';
  str[1] = 'x';
  for (int i = 7; i >= 2; i--) {
    int digit = val % 16;
    if (digit > 9) str[i] = 'a' + digit - 10;
    else str[i] = '0' + digit;
    val >>= 4;
  }
  str[8] = 0;
}


/** 
 * @brief Print current profile settings to given stream
 * @param S Stream to send the AT commands to; in our case console or a File
 */
void printCurrentProfile(Stream *S)
{
  char tmp[10];
  S->println(profileSettings.profileName);
  
  S->print("AT AX "); S->println(profileSettings.ax);
  S->print("AT AY "); S->println(profileSettings.ay);
  S->print("AT DX "); S->println(profileSettings.dx);
  S->print("AT DY "); S->println(profileSettings.dy);
  S->print("AT MS "); S->println(profileSettings.ms);
  S->print("AT AC "); S->println(profileSettings.ac);
  S->print("AT MM "); S->println(profileSettings.stickMode);
  S->print("AT RO "); S->println(profileSettings.ro);
  S->print("AT FX "); S->println(profileSettings.fx);
  S->print("AT FY "); S->println(profileSettings.fy);
  S->print("AT SB "); S->println(profileSettings.sb);
  //IR timeout only if not default value
  if(get_IR_timeout() != IR_EDGE_TIMEOUT_US) {
    S->print("AT IT "); S->println(get_IR_timeout());
  }
  S->print("AT TS "); S->println(profileSettings.ts);
  S->print("AT TP "); S->println(profileSettings.tp);
  S->print("AT WS "); S->println(profileSettings.ws);
  S->print("AT SP "); S->println(profileSettings.sp);
  S->print("AT SS "); S->println(profileSettings.ss);
  S->print("AT BT "); S->println(profileSettings.bt);
  S->print("AT KL "); S->println(profileSettings.kbdLayout);
  S->print("AT SC "); makehex(profileSettings.sc, tmp); S->println(tmp);

  printTriggers(S);
  S->flush();
}


/** 
 * @brief Print global settings to given stream
 * @param S Stream to send the AT commands to; in our case console or a File
 */
void printGlobalSettings(Stream *S)
{
  S->print("AT AV "); S->println(globalSettings.audioVolume);
  S->print("AT AB "); S->println(globalSettings.buzzerMode);
  S->print("AT AS "); S->println(globalSettings.guideTones);
  S->print("AT AD "); S->println(globalSettings.thresholdAutoDwell);
  S->print("AT LP "); S->println(globalSettings.thresholdLongPress);
  S->print("AT MP "); S->println(globalSettings.thresholdMultiPress);
  S->print("AT TO "); S->println(globalSettings.thresholdSequence);
  S->flush();
}

/** current time for live reports; remains below 2^31, so that it can be used as normal number everywhere */
static void printTime(uint32_t now)
{
  console.print("{\"t\":"); console.print(now & 0x7fffffff);
}

void reportInput(uint8_t index, bool active, uint32_t now)
{
  if (!reportPorts) return;
  ReportOutput output;
  console.print("EVENT "); printTime(now);
  console.print(",\"in\":\""); console.print(inputs[index].id);
  console.print("\",\"s\":"); console.print(active ? 1 : 0);
  console.println("}");
}

void reportTrigger(uint8_t index)
{
  if (!reportPorts) return;
  ReportOutput output;
  char steps[TRIGGER_TEXT_LEN];
  printTriggerSteps(&triggers[index], steps, sizeof(steps));
  console.print("EVENT "); printTime(millis());
  console.print(",\"tr\":\""); console.print(steps);
  console.println("\"}");
}

void reportValues()
{
  static uint32_t lastReport = 0;
  static uint32_t lastChecksum = 0;

  if (!reportPorts) return;
  uint32_t now = millis();
  if (now - lastReport < REPORT_MIN_INTERVAL) return;

  // did anything change?
  uint32_t checksum = currentState.actProfile * 31 + currentState.currentBattPercent + (learnModeActive() ? 1000 : 0);
  for (uint8_t i = 0; i < sourceCount(); i++) {
    for (uint8_t n = 0; n < source(i)->inputTotal(); n++)
      checksum = checksum * 31 + inputActive(source(i)->input(n));
    for (uint8_t c = 0; c < source(i)->channelCount(); c++)
      checksum = checksum * 31 + (uint32_t)source(i)->channelValue(c);
  }
  if ((checksum == lastChecksum) && (now - lastReport < REPORT_MAX_INTERVAL)) return;
  lastChecksum = checksum;
  lastReport = now;

  ReportOutput output;
  console.print("LIVE "); printTime(now);
  console.print(",\"profile\":"); console.print(currentState.actProfile);
  if (learnModeActive()) console.print(",\"learn\":1");
  if (currentState.currentBattPercent >= 0) { console.print(",\"bat\":"); console.print(currentState.currentBattPercent); }

  console.print(",\"in\":[");
  const char *separator = "";
  for (uint8_t i = 0; i < sourceCount(); i++) {
    for (uint8_t n = 0; n < source(i)->inputTotal(); n++) {
      if (!inputActive(source(i)->input(n))) continue;
      console.print(separator); console.print("\""); console.print(inputs[source(i)->input(n)].id); console.print("\"");
      separator = ",";
    }
  }
  console.print("],\"v\":{");
  separator = "";
  for (uint8_t i = 0; i < sourceCount(); i++) {
    if (!source(i)->channelCount()) continue;
    console.print(separator); console.print("\""); console.print(source(i)->id); console.print("\":[");
    for (uint8_t c = 0; c < source(i)->channelCount(); c++) {
      if (c) console.print(",");
      console.print(source(i)->channelValue(c));
    }
    console.print("]");
    separator = ",";
  }
  console.println("}}");
}

static void printText(const char *name, const char *value)
{
  console.print("\""); console.print(name); console.print("\":\""); console.print(value); console.print("\"");
}

static void printNumber(const char *name, long value)
{
  console.print("\""); console.print(name); console.print("\":"); console.print(value);
}

static void printHex(const char *name, uint16_t value)
{
  char hex[8];
  snprintf(hex, sizeof(hex), "0x%04X", value);
  printText(name, hex);
}

static void reportSource(InputSource *s)
{
  console.print("{"); printText("id", s->id);
  console.print(","); printText("type", s->type);
  console.print(","); printText("label", s->label);
  console.print(","); printText("hw", s->hardware());

  console.print(",\"inputs\":[");
  for (uint8_t n = 0; n < s->inputTotal(); n++) {
    const struct Input *in = &inputs[s->input(n)];
    console.print(n ? ",{" : "{"); printText("id", in->id);
    console.print(","); printText("label", in->label);
    if (in->supersedes) { console.print(","); printText("supersedes", in->supersedes); }
    console.print("}");
  }
  console.print("],\"channels\":[");
  for (uint8_t c = 0; c < s->channelCount(); c++) {
    const struct ChannelInfo *ch = &s->channels()[c];
    console.print(c ? ",{" : "{"); printText("id", ch->id);
    console.print(","); printText("label", ch->label);
    console.print(","); printNumber("min", ch->min);
    console.print(","); printNumber("max", ch->max);
    console.print("}");
  }
  console.print("],\"params\":[");
  for (uint8_t p = 0; p < s->paramCount(); p++) {
    const struct ParamInfo *par = &s->params()[p];
    console.print(p ? ",{" : "{"); printText("cmd", par->cmd);
    console.print(","); printText("label", par->label);
    console.print(","); printNumber("min", par->min);
    console.print(","); printNumber("max", par->max);
    console.print("}");
  }
  console.print("]}");
}

void reportCapabilities()
{
  console.print("{"); printText("device", moduleName);
  console.print(","); printText("version", VERSION_STRING);
  console.print(","); printNumber("protocol", PROTOCOL_VERSION);

  // board names are also used by the firmware update function of the WebGUI
  #ifdef ARDUINO_RASPBERRY_PI_PICO
    console.print(","); printText("board", "Raspberry_Pi_Pico");
  #elif defined(ARDUINO_RASPBERRY_PI_PICO_W)
    console.print(","); printText("board", "Raspberry_Pi_Pico_W");
  #elif defined(ARDUINO_RASPBERRY_PI_PICO_2)
    console.print(","); printText("board", "Raspberry_Pi_Pico_2");
  #elif defined(ARDUINO_RASPBERRY_PI_PICO_2W)
    console.print(","); printText("board", "Raspberry_Pi_Pico_2W");
  #elif defined(ARDUINO_NANO_RP2040_CONNECT)
    console.print(","); printText("board", "ARDUINO_NANO_RP2040_CONNECT");
  #else
    console.print(","); printText("board", "UNKNOWN");
  #endif

  // USB device descriptor
  const tusb_desc_device_t* desc = (const tusb_desc_device_t*) tud_descriptor_device_cb();
  console.print(","); printHex("vid", desc->idVendor);
  console.print(","); printHex("pid", desc->idProduct);

  // sensor detection takes some time after startup: ask again later if this is false
  bool infoReady = sourcesReady();
  #ifdef FLIPMOUSE
    infoReady = infoReady && btModuleReady();
  #endif
  console.print(",\"ready\":"); console.print(infoReady ? "true" : "false");

  FSInfo fs_info;
  if (LittleFS.begin() && LittleFS.info(fs_info)) {
    console.print(",\"storage\":{"); printNumber("total", fs_info.totalBytes);
    console.print(","); printNumber("used", fs_info.usedBytes);
    console.print("}");
  }

  console.print(",\"profiles\":{"); printNumber("max", MAX_PROFILES);
  console.print(","); printNumber("maxNameLength", MAX_PROFILENAME_LEN);
  console.print("}");

  console.print(",\"features\":[\"usb\",\"ir\",\"buzzer\",\"longpress-tones\"");
  #ifdef FLIPMOUSE
    if (isBluetoothAvailable()) console.print(",\"bt\"");
    console.print(",\"bt-addon\",\"bt-update\"");
    if (btModuleHasWifi()) console.print(",\"bt-pairings\",\"bt-select\",\"bt-joystick\",\"wifi\"");
  #else
    console.print(",\"bt\",\"bt-pairings\",\"bt-select\",\"bt-joystick\",\"wifi\"");
  #endif
  #ifdef AUDIO_SIGNAL_PIN
    console.print(",\"audio\"");
  #endif
  #ifdef RP2350
    console.print(",\"battery\"");
  #endif

  console.print("],\"trigger\":{"); printNumber("maxSteps", MAX_TRIGGER_STEPS);
  console.print(","); printNumber("maxTriggers", MAX_TRIGGERS);
  console.print(","); printNumber("maxCount", MAX_TRIGGER_PRESSES);
  console.print(","); printNumber("bmButtons", NUMBER_OF_PHYSICAL_BUTTONS);
  console.print(",\"gestures\":[\"press\",\"long\",\"release\"]},\"sources\":[");
  for (uint8_t i = 0; i < sourceCount(); i++) {
    if (i) console.print(",");
    reportSource(source(i));
  }
  console.println("]}");
}
