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
#include "input/sources.h"
#include "input/triggers.h"
#include <LittleFS.h>

/**
  static variables for report management
*/
uint8_t reportRawValues = 0;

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
 * @brief Print current slot settings to given stream
 * @param S Stream to send the AT commands to; in our case Serial or a File
 */
void printCurrentSlot(Stream *S)
{
  char tmp[10];
  S->println(slotSettings.slotName);
  
  S->print("AT AX "); S->println(slotSettings.ax);
  S->print("AT AY "); S->println(slotSettings.ay);
  S->print("AT DX "); S->println(slotSettings.dx);
  S->print("AT DY "); S->println(slotSettings.dy);
  S->print("AT MS "); S->println(slotSettings.ms);
  S->print("AT AC "); S->println(slotSettings.ac);
  S->print("AT MM "); S->println(slotSettings.stickMode);
  S->print("AT RO "); S->println(slotSettings.ro);
  S->print("AT SB "); S->println(slotSettings.sb);
  //IR timeout only if not default value
  if(get_IR_timeout() != IR_EDGE_TIMEOUT_US) {
    S->print("AT IT "); S->println(get_IR_timeout());
  }
  S->print("AT TS "); S->println(slotSettings.ts);
  S->print("AT TP "); S->println(slotSettings.tp);
  S->print("AT WS "); S->println(slotSettings.ws);
  S->print("AT SP "); S->println(slotSettings.sp);
  S->print("AT SS "); S->println(slotSettings.ss);
  S->print("AT BT "); S->println(slotSettings.bt);
  S->print("AT KL "); S->println(slotSettings.kbdLayout);
  S->print("AT SC "); makehex(slotSettings.sc, tmp); S->println(tmp);

  printTriggers(S);
  S->flush();
}


/** 
 * @brief Print global settings to given stream
 * @param S Stream to send the AT commands to; in our case Serial or a File
 */
void printGlobalSettings(Stream *S)
{
  S->print("AT AV "); S->println(globalSettings.audioVolume);
  S->print("AT AB "); S->println(globalSettings.buzzerMode);
  S->print("AT AS "); S->println(globalSettings.sequenceTones);
  S->print("AT AD "); S->println(globalSettings.thresholdAutoDwell);
  S->print("AT LP "); S->println(globalSettings.thresholdLongPress);
  S->print("AT MP "); S->println(globalSettings.thresholdMultiPress);
  S->print("AT TO "); S->println(globalSettings.thresholdSequence);
  S->flush();
}

/** current time for live reports; remains below 2^31, so that it can be used as normal number everywhere */
static void printTime(uint32_t now)
{
  Serial.print("{\"t\":"); Serial.print(now & 0x7fffffff);
}

void reportInput(uint8_t index, bool active, uint32_t now)
{
  if (!reportRawValues) return;
  Serial.print("EVENT "); printTime(now);
  Serial.print(",\"in\":\""); Serial.print(inputs[index].id);
  Serial.print("\",\"s\":"); Serial.print(active ? 1 : 0);
  Serial.println("}");
}

void reportTrigger(uint8_t index)
{
  if (!reportRawValues) return;
  char steps[TRIGGER_TEXT_LEN];
  printTriggerSteps(&triggers[index], steps, sizeof(steps));
  Serial.print("EVENT "); printTime(millis());
  Serial.print(",\"tr\":\""); Serial.print(steps);
  Serial.println("\"}");
}

void reportValues()
{
  static uint32_t lastReport = 0;
  static uint32_t lastChecksum = 0;

  if (!reportRawValues) return;
  uint32_t now = millis();
  if (now - lastReport < REPORT_MIN_INTERVAL) return;

  // did anything change?
  uint32_t checksum = currentState.actSlot * 31 + currentState.currentBattPercent + (learnModeActive() ? 1000 : 0);
  for (uint8_t i = 0; i < sourceCount(); i++) {
    for (uint8_t n = 0; n < source(i)->inputTotal(); n++)
      checksum = checksum * 31 + inputActive(source(i)->input(n));
    for (uint8_t c = 0; c < source(i)->channelCount(); c++)
      checksum = checksum * 31 + (uint32_t)source(i)->channelValue(c);
  }
  if ((checksum == lastChecksum) && (now - lastReport < REPORT_MAX_INTERVAL)) return;
  lastChecksum = checksum;
  lastReport = now;

  Serial.print("LIVE "); printTime(now);
  Serial.print(",\"slot\":"); Serial.print(currentState.actSlot);
  if (learnModeActive()) Serial.print(",\"learn\":1");
  if (currentState.currentBattPercent >= 0) { Serial.print(",\"bat\":"); Serial.print(currentState.currentBattPercent); }

  Serial.print(",\"in\":[");
  const char *separator = "";
  for (uint8_t i = 0; i < sourceCount(); i++) {
    for (uint8_t n = 0; n < source(i)->inputTotal(); n++) {
      if (!inputActive(source(i)->input(n))) continue;
      Serial.print(separator); Serial.print("\""); Serial.print(inputs[source(i)->input(n)].id); Serial.print("\"");
      separator = ",";
    }
  }
  Serial.print("],\"v\":{");
  separator = "";
  for (uint8_t i = 0; i < sourceCount(); i++) {
    if (!source(i)->channelCount()) continue;
    Serial.print(separator); Serial.print("\""); Serial.print(source(i)->id); Serial.print("\":[");
    for (uint8_t c = 0; c < source(i)->channelCount(); c++) {
      if (c) Serial.print(",");
      Serial.print(source(i)->channelValue(c));
    }
    Serial.print("]");
    separator = ",";
  }
  Serial.println("}}");
}

void deleteUnusedFiles() {
    Dir dir = LittleFS.openDir("/"); // Open directory
    while (dir.next()) { // Iterate over files & subdirectories
        if ((!dir.isDirectory()) && (dir.fileName() != "rev.bin"))
        LittleFS.remove(dir.fileName());
    }
}

void listFilesRecursive(String dirName, int level) {
    Dir dir = LittleFS.openDir(dirName); // Open directory
    while (dir.next()) { // Iterate over files & subdirectories
        for (int i = 0; i < level; i++) Serial.print("  "); // Indentation

        Serial.print(dir.isDirectory() ? "[DIR] " : "File: ");
        Serial.print(dir.fileName());
        Serial.print(" - Size: ");
        Serial.print(dir.fileSize());
        Serial.println(" bytes");

        // If it's a directory, call this function recursively
        if (dir.isDirectory()) {
            listFilesRecursive(dir.fileName(), level + 1);
        }
    }
}

/**
   @name reportFiles
   @brief prints all files and directories present in the LitteFS flash file system
   @return none
*/
void reportFiles() {
  // deleteUnusedFiles();
  listFilesRecursive("/", 0);
}


static void printText(const char *name, const char *value)
{
  Serial.print("\""); Serial.print(name); Serial.print("\":\""); Serial.print(value); Serial.print("\"");
}

static void printNumber(const char *name, long value)
{
  Serial.print("\""); Serial.print(name); Serial.print("\":"); Serial.print(value);
}

static void printHex(const char *name, uint16_t value)
{
  char hex[8];
  snprintf(hex, sizeof(hex), "0x%04X", value);
  printText(name, hex);
}

static void reportSource(InputSource *s)
{
  Serial.print("{"); printText("id", s->id);
  Serial.print(","); printText("type", s->type);
  Serial.print(","); printText("label", s->label);
  Serial.print(","); printText("hw", s->hardware());

  Serial.print(",\"inputs\":[");
  for (uint8_t n = 0; n < s->inputTotal(); n++) {
    const struct Input *in = &inputs[s->input(n)];
    Serial.print(n ? ",{" : "{"); printText("id", in->id);
    Serial.print(","); printText("label", in->label);
    if (in->supersedes) { Serial.print(","); printText("supersedes", in->supersedes); }
    Serial.print("}");
  }
  Serial.print("],\"channels\":[");
  for (uint8_t c = 0; c < s->channelCount(); c++) {
    const struct ChannelInfo *ch = &s->channels()[c];
    Serial.print(c ? ",{" : "{"); printText("id", ch->id);
    Serial.print(","); printText("label", ch->label);
    Serial.print(","); printNumber("min", ch->min);
    Serial.print(","); printNumber("max", ch->max);
    Serial.print("}");
  }
  Serial.print("],\"params\":[");
  for (uint8_t p = 0; p < s->paramCount(); p++) {
    const struct ParamInfo *par = &s->params()[p];
    Serial.print(p ? ",{" : "{"); printText("cmd", par->cmd);
    Serial.print(","); printText("label", par->label);
    Serial.print(","); printNumber("min", par->min);
    Serial.print(","); printNumber("max", par->max);
    Serial.print("}");
  }
  Serial.print("]}");
}

void reportCapabilities()
{
  Serial.print("{"); printText("device", moduleName);
  Serial.print(","); printText("version", VERSION_STRING);
  Serial.print(","); printNumber("protocol", PROTOCOL_VERSION);

  // board names are also used by the firmware update function of the WebGUI
  #ifdef ARDUINO_RASPBERRY_PI_PICO
    Serial.print(","); printText("board", "Raspberry_Pi_Pico");
  #elif defined(ARDUINO_RASPBERRY_PI_PICO_W)
    Serial.print(","); printText("board", "Raspberry_Pi_Pico_W");
  #elif defined(ARDUINO_RASPBERRY_PI_PICO_2)
    Serial.print(","); printText("board", "Raspberry_Pi_Pico_2");
  #elif defined(ARDUINO_RASPBERRY_PI_PICO_2W)
    Serial.print(","); printText("board", "Raspberry_Pi_Pico_2W");
  #elif defined(ARDUINO_NANO_RP2040_CONNECT)
    Serial.print(","); printText("board", "ARDUINO_NANO_RP2040_CONNECT");
  #else
    Serial.print(","); printText("board", "UNKNOWN");
  #endif

  // USB device descriptor
  const tusb_desc_device_t* desc = (const tusb_desc_device_t*) tud_descriptor_device_cb();
  Serial.print(","); printHex("vid", desc->idVendor);
  Serial.print(","); printHex("pid", desc->idProduct);

  // sensor detection takes some time after startup: ask again later if this is false
  Serial.print(",\"ready\":"); Serial.print(sourcesReady() ? "true" : "false");

  FSInfo fs_info;
  if (LittleFS.begin() && LittleFS.info(fs_info)) {
    Serial.print(",\"storage\":{"); printNumber("total", fs_info.totalBytes);
    Serial.print(","); printNumber("used", fs_info.usedBytes);
    Serial.print("}");
  }

  Serial.print(",\"features\":[\"usb\",\"ir\",\"buzzer\"");
  #ifdef FLIPMOUSE
    if (isBluetoothAvailable()) Serial.print(",\"bt\"");
    Serial.print(",\"bt-addon\"");
  #else
    Serial.print(",\"bt\"");
  #endif
  #ifdef AUDIO_SIGNAL_PIN
    Serial.print(",\"audio\"");
  #endif
  #ifdef RP2350
    Serial.print(",\"battery\"");
  #endif

  Serial.print("],\"trigger\":{"); printNumber("maxSteps", MAX_TRIGGER_STEPS);
  Serial.print(","); printNumber("maxTriggers", MAX_TRIGGERS);
  Serial.print(","); printNumber("maxCount", MAX_TRIGGER_PRESSES);
  Serial.print(","); printNumber("bmButtons", NUMBER_OF_PHYSICAL_BUTTONS);
  Serial.print(",\"gestures\":[\"press\",\"long\",\"release\"]},\"sources\":[");
  for (uint8_t i = 0; i < sourceCount(); i++) {
    if (i) Serial.print(",");
    reportSource(source(i));
  }
  Serial.println("]}");
}
