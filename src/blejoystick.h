/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: blejoystick.h - switches the joystick via Bluetooth on or off (AT BJ). It is switched off by default, because iPhones and iPads can
  have problems with Bluetooth devices which contain a joystick. Mouse and keyboard are always available, and so is the joystick via USB.

  Computers and phones read the description of a Bluetooth device only while pairing. Therefore they have to be paired again after a change.

  FABI:      the current connection is closed, afterwards the new description is used
  FLipMouse: the setting is stored in the Bluetooth module ($JP), which has to be restarted. This is delayed until Wi-Fi is switched off

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html
*/
#ifndef _BLEJOYSTICK_H_
#define _BLEJOYSTICK_H_

#include <Arduino.h>

/** To be called after initStorage() and before starting Bluetooth: reads the setting */
void initBleJoystick();

/** Performs "AT BJ <on, off, state>" and prints the answer */
void bleJoystickCommand(const char *parameter);

bool bleJoystickEnabled();

/** Stores the setting. @return false if this is not possible */
bool storeBleJoystick(bool enabled);

// --- implemented in bluetooth.cpp for FABI, in btmodule.cpp for the FLipMouse ---
/** Changes the setting: calls storeBleJoystick() and prints "OK" or an error message */
void changeBleJoystick(bool enabled);
/** @return false if the setting was changed, but is not used yet */
bool bleJoystickApplied();

#endif
