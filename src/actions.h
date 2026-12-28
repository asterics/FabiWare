/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: actions.h - connects triggers with AT commands: handling of AT TR, execution of actions, learn mode

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _ACTIONS_H_
#define _ACTIONS_H_

#include <Arduino.h>

#define DEFAULT_LONG_PRESS_TIME   1000    // ms, see AT LP
#define DEFAULT_MULTI_PRESS_TIME   400    // ms, see AT MP
#define DEFAULT_SEQUENCE_TIME      750    // ms, see AT TO
#define MAX_LEARN_TIME              60    // seconds, see AT LM

/** Sets the default triggers of the device */
void loadDefaultTriggers();

/** Handles "AT TR <parameter>", see commands.h */
void triggerCommand(const char *text);

/** Assigns an action to a button number of the former "AT BM" command (index starting with 0).
    Used for loading profiles which were saved with firmware versions before v4 */
void assignLegacyButton(int index, uint8_t cmd, int16_t value, const char *param);

/** Former SIP / PUFF buttons can also be the side buttons of a FABI joystick module; as this is unknown until the
    sensors were detected, this function has to be called before initSensorSources() */
void resolveLegacyButtons();

/** Prints all triggers of the current profile as AT commands */
void printTriggers(Print *S);

/** If an action loads the profile "from" (AT LO, also as part of a macro), the name is replaced. Returns true if changed. */
bool renameProfileInAction(String &action, const char *from, const char *to);

/** The same for all triggers of the current profile */
void renameProfileInTriggers(const char *from, const char *to);

/** Applies the time settings (AT LP, AT MP, AT TO) */
void updateTriggerTimings();

/** Learn mode: inputs are reported (see AT SR), but do not perform any actions and the stick does not move the cursor.
    It ends automatically, so that a user can not lose control of the computer. */
void startLearnMode(uint16_t seconds);
bool learnModeActive();
void updateLearnMode();

#endif
