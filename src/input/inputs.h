/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: inputs.h - registry of all digital inputs ("what can the user do?")

  An input is anything which can be active or inactive: a push button, a stick
  direction, a sip, a strong puff... Sensors register their inputs by name (see
  sources.cpp); triggers (see triggers.h) refer to these names.
  This module does not depend on the Arduino framework, so that it can be tested
  on a PC (see test/run.sh).

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _INPUTS_H_
#define _INPUTS_H_

#include <stdint.h>

#define MAX_INPUTS      40      // registered inputs + inputs which are only known by name
#define INPUT_ID_LEN    16      // maximum length of an input name (including terminating 0)
#define INPUT_NONE      0xFF

struct Input {
  char id[INPUT_ID_LEN];        // name as used in triggers, e.g. "b1" or "strongsip"
  const char *label;            // text for the user: "english // german"
  const char *supersedes;       // name of the weaker input which occurs on the way to this one (or 0),
                                // e.g. a strong sip always starts as a normal sip
  bool present;                 // false: used by a trigger, but no sensor offers it at the moment
  uint8_t settleMs;             // a change is accepted after the raw state was stable for this time
  uint8_t lockMs;               // after an accepted change, further changes are ignored for this time
  bool raw;
  bool state;
  uint32_t rawSince;
  uint32_t stateSince;
};

extern struct Input inputs[MAX_INPUTS];
extern uint8_t inputCount;

/** Called for every accepted change of an input; implemented by the application (see actions.cpp) */
extern void onInputEdge(uint8_t index, bool active, uint32_t now);

/** Removes all inputs */
void clearInputs();

/** Announces an input which is offered by a sensor. Returns its index or INPUT_NONE if the table is full */
uint8_t registerInput(const char *id, const char *label, uint8_t settleMs, uint8_t lockMs, const char *supersedes = 0);

/** Returns the index of the input with the given name (case insensitive).
    If create is set, an unknown name is stored as input which is not present. That way a profile keeps its
    triggers even if the according sensor is currently not connected. */
uint8_t findInput(const char *id, bool create = false);

/** True if the input exists and is offered by a connected sensor */
bool inputPresent(const char *id);

/** Gives an input which is only known by name (not present) another name */
void renameAbsentInput(const char *from, const char *to);

/** Has to be called periodically with the raw state; performs debouncing and reports edges */
void setInput(uint8_t index, bool active, uint32_t now);

/** Current (debounced) state */
bool inputActive(uint8_t index);

/** True if x is the weaker version of strong (see Input::supersedes) */
bool inputSuperseded(uint8_t x, uint8_t strong);

#endif
