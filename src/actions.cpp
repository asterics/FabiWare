/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: actions.cpp - connects triggers with AT commands: handling of AT TR, execution of actions, learn mode

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#include "actions.h"
#include "input/triggers.h"
#include "input/sources.h"
#include "infrared.h"
#include "keys.h"
#include "parser.h"
#include "reporting.h"
#include "tone.h"

static uint32_t actionStart = 0;
static bool legacySipPuffUsed = false;
static uint32_t learnStart = 0;
static uint32_t learnDuration = 0;    // 0: learn mode is not active


//
//  Interface to the input / trigger modules
//

void onInputEdge(uint8_t index, bool active, uint32_t now)
{
  #ifdef RP2350
    userActivity();   // keep system from going into dormant mode (see lpwFuncs.h)
  #endif
  reportInput(index, active, now);
  triggerEdge(index, active, now);
}

bool triggerActionIsHold(uint8_t cmd)
{
  switch (cmd) {
    case CMD_PL: case CMD_PR: case CMD_PM:
    case CMD_HL: case CMD_HR: case CMD_HM:
    case CMD_JP: case CMD_JH:
    case CMD_J0: case CMD_J1: case CMD_J2: case CMD_J3: case CMD_J4: case CMD_J5:
    case CMD_MX: case CMD_MY:
    case CMD_KH: case CMD_IH:
      return true;
  }
  return false;
}

void triggerActionBegin(uint8_t index)
{
  static char param[WORKINGMEM_SIZE];   // copy, because the action might load another profile
  uint8_t cmd = triggers[index].action.cmd;
  int16_t value = triggers[index].action.value;

  strncpy(param, triggerParam(index), sizeof(param) - 1);
  reportTrigger(index);
  actionStart = millis();
  if (cmd == CMD_CA) return;    // calibration is performed as soon as the user action has ended
  performCommand(cmd, value, param, 1);
}

void triggerActionEnd(uint8_t index)
{
  uint8_t cmd = triggers[index].action.cmd;
  int16_t value = triggers[index].action.value;
  uint32_t duration = millis() - actionStart;
  bool shortPulse = duration < DEFAULT_CLICK_TIME;    // e.g. the action of a sequence

  if (shortPulse && triggerActionIsHold(cmd)) delay(DEFAULT_CLICK_TIME - duration);

  switch (cmd) {
    // release mouse actions
    case CMD_MX:
      currentState.autoMoveX = 0;
      if (shortPulse) mouseMove(value, 0);
      break;
    case CMD_MY:
      currentState.autoMoveY = 0;
      if (shortPulse) mouseMove(0, value);
      break;
    case CMD_PL:
    case CMD_HL:
      mouseRelease(MOUSE_LEFT);
      break;
    case CMD_PR:
    case CMD_HR:
      mouseRelease(MOUSE_RIGHT);
      break;
    case CMD_PM:
    case CMD_HM:
      mouseRelease(MOUSE_MIDDLE);
      break;
    // release gamepad actions
    case CMD_JP: joystickButton(value, 0); break;
    case CMD_J0: joystickAxis(0, 512); break;
    case CMD_J1: joystickAxis(1, 512); break;
    case CMD_J2: joystickAxis(2, 512); break;
    case CMD_J3: joystickAxis(3, 512); break;
    case CMD_J4: joystickAxis(4, 512); break;
    case CMD_J5: joystickAxis(5, 512); break;
    case CMD_JH: joystickHat(-1); break;
    // release keyboard actions
    case CMD_KH: {
      char keys[WORKINGMEM_SIZE] = {0};
      strncpy(keys, triggerParam(index), sizeof(keys) - 1);
      releaseKeys(keys);
      break;
    }
    // release infrared actions
    case CMD_IH: stop_IR_command(); break;
    // actions which start when the user action has ended
    case CMD_CA: performCommand(cmd, value, 0, 1); break;
  }
}

// audio guide for triggers, can be muted independently of other tones
static void sequenceTone(uint8_t kind, uint8_t param)
{
  if (globalSettings.guideTones & GUIDE_TONES_SEQUENCE) makeTone(kind, param);
}

void triggerSequenceDone(uint8_t index)
{
  const char *first = inputs[triggers[index].steps[0].input].id;
  sequenceTone(strstr(first, "puff") ? TONE_EXIT_STRONGPUFF : TONE_EXIT_STRONGSIP, 0);
}

void triggerSequenceStep(uint8_t steps)
{
  sequenceTone(TONE_SEQUENCE_STEP, steps);
}

void triggerSequenceCancelled()
{
  sequenceTone(TONE_SEQUENCE_CANCEL, 0);
}

void triggerLongPressReached(uint8_t number)
{
  if (globalSettings.guideTones & GUIDE_TONES_LONGPRESS) makeTone(TONE_LONGPRESS, number);
}


//
//  AT TR
//

static void printAction(Print *S, uint8_t index)
{
  const struct TriggerAction *a = &triggers[index].action;
  S->print(atCommands[a->cmd].atCmd);
  switch (atCommands[a->cmd].partype) {
    case PARTYPE_UINT:
    case PARTYPE_INT: S->print(" "); S->print(a->value); break;
    case PARTYPE_STRING:
      if (*triggerParam(index)) { S->print(" "); S->print(triggerParam(index)); }
      break;
  }
}

void printTriggers(Print *S)
{
  char steps[TRIGGER_TEXT_LEN];
  for (uint8_t i = 0; i < triggerCount; i++) {
    printTriggerSteps(&triggers[i], steps, sizeof(steps));
    S->print("AT TR "); S->print(steps); S->print(" : ");
    printAction(S, i);
    S->println("");
  }
}

static void answer(enum TriggerResult result)
{
  switch (result) {
    case TRIGGER_OK: if (!commandsFromFile) console.println("OK"); break;
    case TRIGGER_ERR_SYNTAX: console.println("E: invalid trigger condition"); break;
    case TRIGGER_ERR_FULL: console.println("E: trigger memory full"); break;
    case TRIGGER_ERR_NOT_FOUND: console.println("E: not found"); break;
  }
}

void triggerCommand(const char *text)
{
  char buffer[WORKINGMEM_SIZE];
  strncpy(buffer, text, sizeof(buffer) - 1);
  buffer[sizeof(buffer) - 1] = 0;

  if (!strcasecmp(buffer, "list")) {
    printTriggers(&console);
    console.println("OK");
    return;
  }
  if (!strcasecmp(buffer, "clear")) {
    clearTriggers();
    answer(TRIGGER_OK);
    return;
  }
  if (!strncasecmp(buffer, "delete ", 7)) {
    answer(deleteTrigger(buffer + 7));
    return;
  }

  char *action = strchr(buffer, ':');
  if (!action) {
    answer(TRIGGER_ERR_SYNTAX);
    return;
  }
  *action++ = 0;
  while (*action == ' ') action++;
  if (!strncasecmp(action, "AT ", 3)) action += 3;

  struct ParsedCommand c;
  bool valid = splitCommand(action, &c);
  // a trigger can not define other triggers (but can toggle the right mouse button using TR without parameter)
  if (!valid || (c.cmd == CMD_BM) || ((c.cmd == CMD_TR) && c.param && *c.param)) {
    console.println("E: invalid action");
    return;
  }
  answer(addTrigger(buffer, c.cmd, c.num, c.param));
}


//
//  Names of profiles in actions
//

static bool loadsProfile(const String &command, const char *name)
{
  const char *c = command.c_str();
  while (*c == ' ') c++;
  return !strncasecmp(c, "LO ", 3) && !strcmp(c + 3, name);
}

bool renameProfileInAction(String &action, const char *from, const char *to)
{
  if (loadsProfile(action, from)) {
    action = String("LO ") + String(to);
    return true;
  }
  if (strncasecmp(action.c_str(), "MA ", 3)) return false;

  // macro: commands are separated by semicolons, backslash is the escape character (see CMD_MA)
  String result = "MA ";
  bool changed = false;
  const char *p = action.c_str() + 3;
  while (*p) {
    String original = "", command = "";    // with and without escape characters
    bool escaped = false;
    for (; *p && ((*p != ';') || escaped); p++) {
      original += *p;
      escaped = (*p == '\\') && !escaped;
      if (!escaped) command += *p;
    }
    if (loadsProfile(command, from)) {
      original = "LO ";
      for (const char *t = to; *t; t++) {
        if ((*t == ';') || (*t == '\\')) original += '\\';
        original += *t;
      }
      changed = true;
    }
    result += original;
    if (*p) result += *p++;
  }
  if (changed) action = result;
  return changed;
}

void renameProfileInTriggers(const char *from, const char *to)
{
  char steps[TRIGGER_TEXT_LEN];
  for (uint8_t i = 0; i < triggerCount; i++) {
    uint8_t cmd = triggers[i].action.cmd;
    if ((cmd != CMD_LO) && (cmd != CMD_MA)) continue;
    String action = String(atCommands[cmd].atCmd) + String(" ") + String(triggerParam(i));
    if (!renameProfileInAction(action, from, to)) continue;
    printTriggerSteps(&triggers[i], steps, sizeof(steps));
    addTrigger(steps, cmd, 0, action.c_str() + 3);
  }
}


//
//  Former "AT BM" command
//

void assignLegacyButton(int index, uint8_t cmd, int16_t value, const char *param)
{
  static const char *const functions[] = {
    "press(up)", "press(down)", "press(left)", "press(right)",
    "press(sip)", "press(puff)", "press(strongsip)", "press(strongpuff)",
    "press(strongsip) > press(up)", "press(strongsip) > press(down)", "press(strongsip) > press(left)", "press(strongsip) > press(right)",
    "press(strongpuff) > press(up)", "press(strongpuff) > press(down)", "press(strongpuff) > press(left)", "press(strongpuff) > press(right)"
  };
  char button[16];
  const char *steps = button;

  if (index < NUMBER_OF_PHYSICAL_BUTTONS) snprintf(button, sizeof(button), "press(b%u)", (uint8_t)(index + 1));
  else {
    int f = index - NUMBER_OF_PHYSICAL_BUTTONS;
    if (f >= (int)(sizeof(functions) / sizeof(functions[0]))) return;
    steps = functions[f];
    if ((f == 4) || (f == 5)) {
      if (!sourcesReady()) legacySipPuffUsed = true;
      else if (inputPresent("bl")) steps = (f == 4) ? "press(bl)" : "press(br)";
    }
  }
  if (cmd == CMD_NC) deleteTrigger(steps);
  else addTrigger(steps, cmd, value, param);
}

void resolveLegacyButtons()
{
  if (!legacySipPuffUsed || !currentState.useI2CasGPIO) return;
  renameAbsentInput("sip", "bl");
  renameAbsentInput("puff", "br");
}


void loadDefaultTriggers()
{
  clearTriggers();
  #ifdef FLIPMOUSE
    addTrigger("press(b1)", CMD_NE, 0, "");           // button 1: switch to next profile
    addTrigger("press(up)", CMD_KH, 0, "KEY_UP ");    // stick directions: only active if stick mode is "alternative actions"
    addTrigger("press(down)", CMD_KH, 0, "KEY_DOWN ");
    addTrigger("press(left)", CMD_KH, 0, "KEY_LEFT ");
    addTrigger("press(right)", CMD_KH, 0, "KEY_RIGHT ");
    addTrigger("press(sip)", CMD_HL, 0, "");          // sip: hold left mouse button
    addTrigger("press(puff)", CMD_CR, 0, "");         // puff: click right
    addTrigger("press(strongpuff)", CMD_CA, 0, "");   // strong puff: calibrate
  #else
    addTrigger("press(b1)", CMD_KH, 0, "KEY_SPACE ");
    addTrigger("press(b2)", CMD_KH, 0, "KEY_ENTER ");
    addTrigger("press(b3)", CMD_CL, 0, "");
  #endif
}

void updateTriggerTimings()
{
  triggerTimings.longPress = globalSettings.thresholdLongPress;
  triggerTimings.multiPress = globalSettings.thresholdMultiPress;
  triggerTimings.sequence = globalSettings.thresholdSequence;
}


//
//  Learn mode
//

void startLearnMode(uint16_t seconds)
{
  if (seconds > MAX_LEARN_TIME) seconds = MAX_LEARN_TIME;
  bool wasActive = learnDuration > 0;
  learnDuration = seconds * 1000UL;
  learnStart = millis();
  if (wasActive != (seconds > 0)) pauseTriggers(seconds > 0);
}

bool learnModeActive()
{
  return learnDuration > 0;
}

void updateLearnMode()
{
  if (learnDuration && (millis() - learnStart >= learnDuration)) startLearnMode(0);
}
