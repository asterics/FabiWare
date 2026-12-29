/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: triggers.h - trigger table and trigger engine

  A trigger consists of 1..MAX_TRIGGER_STEPS steps and an action (= an AT command):

      press(b1,2) > press(strongsip) : CL       double press button 1, then strong sip -> click left

  Gestures which can be used for a step:
      press(<input>)          pressed (once)
      press(<input>,<n>)      pressed n times in a row, within the multi press time  (AT MP)
      long(<input>)           pressed for at least the long press time               (AT LP)
      long(<input>,<ms>)      pressed for at least <ms> milliseconds
      release(<input>)        released

  Triggers which start with the same steps share these steps, i.e. all triggers form a tree.
  The tree is not stored, it results from comparing the steps: a node of the tree is described by
  a trigger and the number of steps (the "depth") which are already done.

  The engine only waits where this is necessary to decide between several triggers:
  - "press(b1)" is executed immediately, except if there is also a long or multiple press of b1
  - if there is "press(strongsip)" and "press(strongsip) > press(up)", the action of the first one is
    executed when no further step was started within the sequence time (AT TO), starting with the release
    of strongsip. Any input which does not continue the sequence ends the waiting, too.
  - as long as the input of the previous step is held, the last step can be repeated
    (hold b1 and press b2 several times)

  This module does not depend on the Arduino framework (see test/run.sh).

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _TRIGGERS_H_
#define _TRIGGERS_H_

#include <stdint.h>
#include <stddef.h>
#include "inputs.h"

#define MAX_TRIGGERS            48    // maximum number of triggers per profile
#define MAX_TRIGGER_STEPS        5    // maximum number of steps of one trigger
#define MAX_TRIGGER_PRESSES      5    // maximum number n for press(<input>,<n>)
#define MAX_TRIGGER_TIME     30000    // maximum time for long(<input>,<ms>)
#define TRIGGER_PARAM_BUFFER  3000    // memory for the string parameters of all actions of a profile
#define TRIGGER_TEXT_LEN       160    // buffer size needed for the conditions of one trigger as text

enum TriggerGesture { GESTURE_PRESS, GESTURE_LONG, GESTURE_RELEASE };

struct TriggerStep {
  uint8_t input;                // index of the input, see inputs.h
  uint8_t gesture;              // see TriggerGesture
  uint8_t count;                // number of presses (GESTURE_PRESS)
  uint16_t ms;                  // minimum hold time (GESTURE_LONG), 0 = use long press time
};

struct TriggerAction {
  uint8_t cmd;                  // AT command identifier (see commands.h)
  int16_t value;                // numeric parameter
  uint16_t param;               // string parameter (offset in parameter buffer)
};

struct Trigger {
  uint8_t stepCount;
  struct TriggerStep steps[MAX_TRIGGER_STEPS];
  struct TriggerAction action;
};

struct TriggerTimings {
  uint16_t longPress;           // AT LP
  uint16_t multiPress;          // AT MP
  uint16_t sequence;            // AT TO
};

enum TriggerResult { TRIGGER_OK, TRIGGER_ERR_SYNTAX, TRIGGER_ERR_FULL, TRIGGER_ERR_NOT_FOUND };

/**
   functions which have to be provided by the application (see actions.cpp)
*/
extern void triggerActionBegin(uint8_t trigger);    // perform the action
extern void triggerActionEnd(uint8_t trigger);      // the user action has ended: release held keys etc.
extern bool triggerActionIsHold(uint8_t cmd);       // does this command hold something until the user action ends?
extern void triggerSequenceDone(uint8_t trigger);   // a trigger with more than one step was completed
extern void triggerSequenceStep(uint8_t steps);     // this number of steps was completed, further ones are possible
extern void triggerSequenceCancelled();             // the sequence was not continued and no action is performed
extern void triggerLongPressReached(uint8_t number); // an input is held and the n-th of its long press times has passed (1 = shortest)

/**
   trigger table
*/
extern struct Trigger triggers[MAX_TRIGGERS];
extern uint8_t triggerCount;
extern struct TriggerTimings triggerTimings;

/** Parses conditions, e.g. "press(b1,2) > long(b2)". Unknown inputs are added to the input table. */
enum TriggerResult parseTriggerSteps(const char *text, struct Trigger *result);

/** Writes the conditions of a trigger in the standard notation. The buffer needs TRIGGER_TEXT_LEN bytes. */
void printTriggerSteps(const struct Trigger *t, char *buffer, size_t size);

/** Adds a trigger or replaces the action of the trigger with the same conditions */
enum TriggerResult addTrigger(const char *steps, uint8_t cmd, int16_t value, const char *param);

/** Deletes the trigger with the given conditions */
enum TriggerResult deleteTrigger(const char *steps);

void clearTriggers();

const char *triggerParam(uint8_t trigger);

/**
   trigger engine
*/

/** Has to be called for every change of an input */
void triggerEdge(uint8_t input, bool active, uint32_t now);

/** Has to be called periodically, handles timeouts */
void updateTriggers(uint32_t now);

/** Ends all actions and forgets the current user interaction. Inputs which are currently active are
    ignored until they are released. */
void resetTriggers();

/** While paused, no actions are performed (e.g. in learn mode) */
void pauseTriggers(bool pause);

/** True if a sequence was started and the given input would continue it */
bool triggerExpects(uint8_t input);

#endif
