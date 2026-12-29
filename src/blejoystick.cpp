/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: blejoystick.cpp - switches the joystick via Bluetooth on or off, see blejoystick.h

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html
*/

#include "FabiWare.h"
#include "blejoystick.h"
#include "eeprom.h"
#include "sensors.h"

static bool enabled = false;

void initBleJoystick()
{
  SensorAccess access;
  File f = LittleFS.open(BLE_JOYSTICK_FILE, "r");
  enabled = f && (f.read() == '1');
  if (f) f.close();
}

bool bleJoystickEnabled() { return enabled; }

bool storeBleJoystick(bool value)
{
  if (value == enabled) return true;
  enabled = value;
  SensorAccess access;
  if (writeFile(BLE_JOYSTICK_FILE, [](Stream *s) { s->println(enabled ? "1" : "0"); })) return true;
  enabled = !value;
  return false;
}

void bleJoystickCommand(const char *parameter)
{
  while (*parameter == ' ') parameter++;
  if (!*parameter || !strcasecmp(parameter, "state")) {
    console.print("{\"joystick\":");
    console.print(enabled ? "true" : "false");
    console.print(",\"applied\":");
    console.print(bleJoystickApplied() ? "true" : "false");
    console.println("}");
  }
  else if (!strcasecmp(parameter, "on")) changeBleJoystick(true);
  else if (!strcasecmp(parameter, "off")) changeBleJoystick(false);
  else console.println("E: unknown parameter");
}
