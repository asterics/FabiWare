/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: triggers.cpp - trigger table and trigger engine (see triggers.h for a description)

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "triggers.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

struct Trigger triggers[MAX_TRIGGERS];
uint8_t triggerCount = 0;
struct TriggerTimings triggerTimings = {1000, 400, 750};

static char paramBuffer[TRIGGER_PARAM_BUFFER] = {0};   // the first byte always is an empty string
static uint16_t paramUsed = 1;

// a node of the tree: the first <depth> steps of trigger <rep>; depth 0 is the root
struct Node {
  uint8_t rep;
  uint8_t depth;
};
static const struct Node root = {0, 0};

// recognition of the gesture which is currently performed with an input
struct Tracker {
  bool active;          // gesture not decided yet
  bool atNode;          // gesture was started as continuation of a sequence (else: at the root)
  uint8_t count;        // number of presses until now
  uint8_t longReached;  // number of long press times which have already passed, see triggerLongPressReached()
  uint16_t serial;      // value of nodeSerial at the start of the gesture
  uint32_t downSince;
  uint32_t upSince;
};

static struct Tracker trackers[MAX_INPUTS];
static bool inputDown[MAX_INPUTS];
static bool pressSeen[MAX_INPUTS];         // the current press started after the last reset
static bool paused = false;
static uint8_t activeAction[MAX_INPUTS];   // trigger+1 whose action lasts until the input is released

static struct Node node = {0, 0};          // current position in the tree
static uint8_t nodeInput = 0;              // input of the last step
static uint32_t nodeSince = 0;             // start of the waiting time for the next step
static bool nodeConsumed = false;          // a longer trigger was already executed from this node
static uint16_t nodeSerial = 0;            // changes with every change of the current node
static uint16_t generation = 0;            // changes with every reset (e.g. if an action loads another profile)


//
//  Trigger table
//

static bool sameStep(const struct TriggerStep *a, const struct TriggerStep *b)
{
  return (a->input == b->input) && (a->gesture == b->gesture) && (a->count == b->count) && (a->ms == b->ms);
}

static bool sameSteps(const struct Trigger *a, const struct Trigger *b, uint8_t depth)
{
  if ((a->stepCount < depth) || (b->stepCount < depth)) return false;
  for (uint8_t i = 0; i < depth; i++)
    if (!sameStep(&a->steps[i], &b->steps[i])) return false;
  return true;
}

static const char *skipSpaces(const char *p)
{
  while (*p == ' ') p++;
  return p;
}

// reads a word consisting of letters, digits, - and _
static const char *readWord(const char *p, char *word, size_t size)
{
  size_t len = 0;
  p = skipSpaces(p);
  while (isalnum((unsigned char)*p) || (*p == '_') || (*p == '-')) {
    if (len + 1 >= size) return 0;
    word[len++] = *p++;
  }
  word[len] = 0;
  return len ? skipSpaces(p) : 0;
}

static const char *parseStep(const char *p, struct TriggerStep *step)
{
  char word[INPUT_ID_LEN];
  const char *input = word;
  char inputWord[INPUT_ID_LEN];
  long number = -1;
  bool numberAllowed = true;

  if (!(p = readWord(p, word, sizeof(word)))) return 0;
  step->gesture = GESTURE_PRESS;
  step->count = 1;
  step->ms = 0;

  if (*p == '(') {
    if (!strcasecmp(word, "press") || !strcasecmp(word, "tap")) ;
    else if (!strcasecmp(word, "double")) { step->count = 2; numberAllowed = false; }
    else if (!strcasecmp(word, "triple")) { step->count = 3; numberAllowed = false; }
    else if (!strcasecmp(word, "long")) { step->gesture = GESTURE_LONG; step->count = 0; }
    else if (!strcasecmp(word, "release")) { step->gesture = GESTURE_RELEASE; step->count = 0; numberAllowed = false; }
    else return 0;

    if (!(p = readWord(p + 1, inputWord, sizeof(inputWord)))) return 0;
    input = inputWord;
    if (*p == ',') {
      char numberWord[8];
      if (!numberAllowed || !(p = readWord(p + 1, numberWord, sizeof(numberWord)))) return 0;
      char *end;
      number = strtol(numberWord, &end, 10);
      if (*end || (number < 1)) return 0;
    }
    if (*p != ')') return 0;
    p = skipSpaces(p + 1);
  }   // else: only the name of an input, short for press(<input>)

  if (number >= 0) {
    if (step->gesture == GESTURE_LONG) {
      if (number > MAX_TRIGGER_TIME) return 0;
      step->ms = number;
    } else {
      if ((number < 1) || (number > MAX_TRIGGER_PRESSES)) return 0;
      step->count = number;
    }
  }
  step->input = findInput(input, true);
  return (step->input == INPUT_NONE) ? 0 : p;
}

enum TriggerResult parseTriggerSteps(const char *text, struct Trigger *result)
{
  memset(result, 0, sizeof(struct Trigger));
  const char *p = text;
  while (true) {
    if (result->stepCount >= MAX_TRIGGER_STEPS) return TRIGGER_ERR_SYNTAX;
    if (!(p = parseStep(p, &result->steps[result->stepCount]))) return TRIGGER_ERR_SYNTAX;
    result->stepCount++;
    if (!*p) return TRIGGER_OK;
    if (*p != '>') return TRIGGER_ERR_SYNTAX;
    p++;
  }
}

void printTriggerSteps(const struct Trigger *t, char *buffer, size_t size)
{
  size_t len = 0;
  buffer[0] = 0;
  for (uint8_t i = 0; i < t->stepCount; i++) {
    const struct TriggerStep *s = &t->steps[i];
    const char *sep = i ? " > " : "";
    const char *id = inputs[s->input].id;
    if (len >= size) return;
    if (s->gesture == GESTURE_RELEASE) len += snprintf(buffer + len, size - len, "%srelease(%s)", sep, id);
    else if (s->gesture == GESTURE_LONG) {
      if (s->ms) len += snprintf(buffer + len, size - len, "%slong(%s,%u)", sep, id, (unsigned)s->ms);
      else len += snprintf(buffer + len, size - len, "%slong(%s)", sep, id);
    }
    else if (s->count > 1) len += snprintf(buffer + len, size - len, "%spress(%s,%u)", sep, id, (unsigned)s->count);
    else len += snprintf(buffer + len, size - len, "%spress(%s)", sep, id);
  }
}

static int findTrigger(const struct Trigger *t)
{
  for (uint8_t i = 0; i < triggerCount; i++)
    if ((triggers[i].stepCount == t->stepCount) && sameSteps(&triggers[i], t, t->stepCount)) return i;
  return -1;
}

static void removeParam(uint16_t offset)
{
  if (!offset) return;
  uint16_t len = strlen(paramBuffer + offset) + 1;
  memmove(paramBuffer + offset, paramBuffer + offset + len, paramUsed - offset - len);
  paramUsed -= len;
  for (uint8_t i = 0; i < triggerCount; i++)
    if (triggers[i].action.param > offset) triggers[i].action.param -= len;
}

enum TriggerResult addTrigger(const char *steps, uint8_t cmd, int16_t value, const char *param)
{
  struct Trigger t;
  enum TriggerResult result = parseTriggerSteps(steps, &t);
  if (result != TRIGGER_OK) return result;
  if (!param) param = "";

  int i = findTrigger(&t);
  size_t len = strlen(param);
  size_t available = TRIGGER_PARAM_BUFFER - paramUsed;
  if ((i >= 0) && triggers[i].action.param) available += strlen(triggerParam(i)) + 1;
  if (((i < 0) && (triggerCount >= MAX_TRIGGERS)) || (len && (len + 1 > available))) return TRIGGER_ERR_FULL;

  resetTriggers();
  if (i < 0) {
    i = triggerCount++;
    triggers[i] = t;
  } else {
    uint16_t old = triggers[i].action.param;
    triggers[i].action.param = 0;
    removeParam(old);
  }
  triggers[i].action.cmd = cmd;
  triggers[i].action.value = value;
  if (len) {
    strcpy(paramBuffer + paramUsed, param);
    triggers[i].action.param = paramUsed;
    paramUsed += len + 1;
  }
  return TRIGGER_OK;
}

enum TriggerResult deleteTrigger(const char *steps)
{
  struct Trigger t;
  enum TriggerResult result = parseTriggerSteps(steps, &t);
  if (result != TRIGGER_OK) return result;
  int i = findTrigger(&t);
  if (i < 0) return TRIGGER_ERR_NOT_FOUND;

  resetTriggers();
  uint16_t old = triggers[i].action.param;
  triggers[i].action.param = 0;
  removeParam(old);
  triggerCount--;
  memmove(&triggers[i], &triggers[i + 1], (triggerCount - i) * sizeof(struct Trigger));
  return TRIGGER_OK;
}

void clearTriggers()
{
  resetTriggers();
  triggerCount = 0;
  paramUsed = 1;
  // forget inputs which were only known because of the deleted triggers
  while (inputCount && !inputs[inputCount - 1].present) inputCount--;
}

const char *triggerParam(uint8_t trigger)
{
  return paramBuffer + triggers[trigger].action.param;
}


//
//  Tree
//

static bool belongsTo(uint8_t trigger, struct Node n)
{
  return !n.depth || sameSteps(&triggers[trigger], &triggers[n.rep], n.depth);
}

// calls the code for every possible next step "s" after node n which uses input x
#define FOR_NEXT_STEPS(n, x, i, s) \
  for (uint8_t i = 0; i < triggerCount; i++) \
    if ((triggers[i].stepCount > (n).depth) && belongsTo(i, n)) \
      if (const struct TriggerStep *s = &triggers[i].steps[(n).depth]) \
        if (s->input == (x))

static bool hasNextSteps(struct Node n)
{
  for (uint8_t i = 0; i < triggerCount; i++)
    if ((triggers[i].stepCount > n.depth) && belongsTo(i, n)) return true;
  return false;
}

// the trigger which ends at this node, or -1
static int triggerAt(struct Node n)
{
  for (uint8_t i = 0; i < triggerCount; i++)
    if ((triggers[i].stepCount == n.depth) && belongsTo(i, n)) return i;
  return -1;
}

static bool continuesWith(struct Node n, uint8_t x)
{
  FOR_NEXT_STEPS(n, x, i, s) if (s->gesture != GESTURE_RELEASE) return true;
  return false;
}

// x is a weak version of an input which would continue the sequence, e.g. sip on the way to strong sip
static bool mayBecomeNextStep(struct Node n, uint8_t x)
{
  for (uint8_t i = 0; i < triggerCount; i++)
    if ((triggers[i].stepCount > n.depth) && belongsTo(i, n) &&
        inputSuperseded(x, triggers[i].steps[n.depth].input)) return true;
  return false;
}

static int findPress(struct Node n, uint8_t x, uint8_t count)
{
  FOR_NEXT_STEPS(n, x, i, s) if ((s->gesture == GESTURE_PRESS) && (s->count == count)) return i;
  return -1;
}

static int findRelease(struct Node n, uint8_t x)
{
  FOR_NEXT_STEPS(n, x, i, s) if (s->gesture == GESTURE_RELEASE) return i;
  return -1;
}

static uint8_t maxPresses(struct Node n, uint8_t x)
{
  uint8_t result = 0;
  FOR_NEXT_STEPS(n, x, i, s) if ((s->gesture == GESTURE_PRESS) && (s->count > result)) result = s->count;
  return result;
}

static uint16_t longTime(const struct TriggerStep *s)
{
  return s->ms ? s->ms : triggerTimings.longPress;
}

// the longest long press which is reached after the given time, or -1
static int findLong(struct Node n, uint8_t x, uint32_t held)
{
  int result = -1;
  uint16_t best = 0;
  FOR_NEXT_STEPS(n, x, i, s)
    if ((s->gesture == GESTURE_LONG) && (longTime(s) <= held) && ((result < 0) || (longTime(s) > best))) {
      result = i;
      best = longTime(s);
    }
  return result;
}

// number of different long press times which are not longer than the given time
static uint8_t countLongTimes(struct Node n, uint8_t x, uint32_t held)
{
  uint8_t count = 0;
  uint16_t last = 0;
  while (true) {
    uint16_t next = 0;
    FOR_NEXT_STEPS(n, x, i, s)
      if ((s->gesture == GESTURE_LONG) && (longTime(s) <= held) && (longTime(s) > last) && (!next || (longTime(s) < next)))
        next = longTime(s);
    if (!next) return count;
    last = next;
    count++;
  }
}

static bool longerPressExists(struct Node n, uint8_t x, uint32_t held)
{
  FOR_NEXT_STEPS(n, x, i, s) if ((s->gesture == GESTURE_LONG) && (longTime(s) > held)) return true;
  return false;
}


//
//  Engine
//
//  Note: executing an action can replace the whole trigger table (e.g. "next profile"). In this case the
//  engine was reset and "generation" has changed; the calling functions must not use any previous state.
//

static void leaveNode()
{
  node = root;
  nodeConsumed = false;
  nodeSerial++;
}

static void endAction(uint8_t x)
{
  if (!activeAction[x]) return;
  uint8_t trigger = activeAction[x] - 1;
  activeAction[x] = 0;
  triggerActionEnd(trigger);
}

// performs the action of a trigger. If the input is still held, the action lasts until it is released.
static void fire(uint8_t trigger, uint8_t x, bool held)
{
  uint16_t gen = generation;
  endAction(x);
  triggerActionBegin(trigger);
  if (gen != generation) return;
  if (held) activeAction[x] = trigger + 1;
  else triggerActionEnd(trigger);
}

// no further step of the sequence will follow: perform the action which was held back (if any)
static void commitNode()
{
  bool consumed = nodeConsumed;
  int trigger = consumed ? -1 : triggerAt(node);
  uint8_t depth = node.depth;
  leaveNode();
  if (trigger < 0) {
    if (depth && !consumed) triggerSequenceCancelled();
    return;
  }
  if (depth > 1) triggerSequenceDone(trigger);
  fire(trigger, nodeInput, inputDown[nodeInput]);
}

// a step was completed: go on in the tree or perform the action
static void advance(struct Node next, uint8_t x, uint8_t repeat, uint32_t now)
{
  if (hasNextSteps(next)) {
    node = next;
    nodeInput = x;
    nodeSince = now;
    nodeConsumed = false;
    nodeSerial++;
    triggerSequenceStep(next.depth);
    return;
  }

  int trigger = triggerAt(next);
  if (next.depth > 1) {
    // stay at the previous step as long as its input is held, so that the last step can be repeated
    if (inputDown[nodeInput] && (nodeInput != x)) nodeConsumed = true;
    else leaveNode();
    triggerSequenceDone(trigger);
  }
  uint16_t gen = generation;
  while (repeat-- && (gen == generation))
    fire(trigger, x, !repeat && inputDown[x]);
}

// decides which gesture is performed with input x, if this is already possible (or if force is set)
static void evaluate(uint8_t x, uint32_t now, bool force)
{
  struct Tracker *t = &trackers[x];
  uint16_t gen = generation;

  while (t->active) {
    bool atNode = t->atNode && node.depth && (t->serial == nodeSerial);
    struct Node n = atNode ? node : root;
    bool down = inputDown[x];
    uint32_t held = (down ? now : t->upSince) - t->downSince;

    int step = -1;
    bool wait = false;
    if (t->count == 1) {
      uint8_t reached = down ? countLongTimes(n, x, held) : 0;
      if (reached > t->longReached) {
        t->longReached = reached;
        triggerLongPressReached(reached);
      }
      step = findLong(n, x, held);
      wait = down && longerPressExists(n, x, held);
    }
    // a press which is held longer than the multi press time is not the first part of a multiple press
    if ((step < 0) && (maxPresses(n, x) > t->count))
      wait |= (down ? held : now - t->upSince) < triggerTimings.multiPress;
    if (wait && !force) return;

    uint8_t repeat = 1;
    if (step < 0) step = findPress(n, x, t->count);
    if ((step < 0) && (t->count > 1)) {     // e.g. 2 presses, but only 1 and 3 are used: same as 2 single presses
      step = findPress(n, x, 1);
      repeat = t->count;
    }

    if ((step < 0) && atNode) {             // does not continue the sequence: treat it as first step
      t->atNode = false;
      t->longReached = 0;
      commitNode();
      if (gen != generation) return;
      continue;
    }

    t->active = false;
    if (step < 0) return;

    struct Node next = {(uint8_t)step, (uint8_t)(n.depth + 1)};
    if (!atNode && node.depth && hasNextSteps(next)) {   // starts a new sequence while another one is waiting
      commitNode();
      if (gen != generation) return;
    }
    advance(next, x, repeat, now);
    return;
  }
}

static bool usedByTrigger(uint8_t x)
{
  for (uint8_t i = 0; i < triggerCount; i++)
    for (uint8_t s = 0; s < triggers[i].stepCount; s++)
      if (triggers[i].steps[s].input == x) return true;
  return false;
}

static void handlePress(uint8_t x, uint32_t now)
{
  uint16_t gen = generation;
  if (!usedByTrigger(x)) return;

  // gestures of other inputs: using x means that no further press will follow
  for (uint8_t y = 0; y < inputCount; y++) {
    struct Tracker *t = &trackers[y];
    if ((y == x) || !t->active) continue;
    if (inputSuperseded(y, x)) {     // y was only the beginning of x (e.g. sip -> strong sip)
      t->active = false;
      continue;
    }
    if (inputDown[y]) {   // y is still held (maybe a long press), but "y, then x" is also possible
      bool atNode = t->atNode && node.depth && (t->serial == nodeSerial);
      int step = findPress(atNode ? node : root, y, t->count);
      if (step < 0) continue;
      struct Node next = {(uint8_t)step, (uint8_t)((atNode ? node.depth : 0) + 1)};
      if (!continuesWith(next, x)) continue;
    }
    evaluate(y, now, true);
    if (gen != generation) return;
  }

  if ((node.depth == 1) && !continuesWith(node, x) && inputSuperseded(nodeInput, x)) leaveNode();

  bool atNode = node.depth && continuesWith(node, x);
  if (node.depth && !atNode) {
    if (mayBecomeNextStep(node, x) || !continuesWith(root, x)) return;
    commitNode();
    if (gen != generation) return;
  }

  struct Tracker *t = &trackers[x];
  if (t->active) t->count++;
  else {
    t->active = true;
    t->atNode = atNode;
    t->serial = nodeSerial;
    t->count = 1;
    t->longReached = 0;
  }
  t->downSince = now;
  evaluate(x, now, false);
}

static void handleRelease(uint8_t x, uint32_t now)
{
  uint16_t gen = generation;
  bool usable = pressSeen[x];
  pressSeen[x] = false;
  trackers[x].upSince = now;
  evaluate(x, now, false);
  if (gen != generation) return;
  endAction(x);
  if (!usable) return;

  if (node.depth) {
    int step = findRelease(node, x);
    if (step >= 0) {
      struct Node next = {(uint8_t)step, (uint8_t)(node.depth + 1)};
      advance(next, x, 1, now);
      return;
    }
  }
  if (node.depth && (nodeInput == x)) {
    if (nodeConsumed) leaveNode();
    else nodeSince = now;       // the waiting time for the next step starts with the release
  }

  int step = findRelease(root, x);
  if (step >= 0) {
    struct Node next = {(uint8_t)step, 1};
    if (node.depth && hasNextSteps(next)) {
      commitNode();
      if (gen != generation) return;
    }
    advance(next, x, 1, now);
  }
}

void triggerEdge(uint8_t input, bool active, uint32_t now)
{
  if (input >= MAX_INPUTS) return;
  updateTriggers(now);
  inputDown[input] = active;
  if (paused) return;
  if (active) {
    pressSeen[input] = true;
    handlePress(input, now);
  }
  else handleRelease(input, now);
}

void updateTriggers(uint32_t now)
{
  uint16_t gen = generation;
  for (uint8_t x = 0; x < inputCount; x++) {
    evaluate(x, now, false);
    if (gen != generation) return;
  }

  if (!node.depth) return;
  for (uint8_t x = 0; x < inputCount; x++)     // next step was started, but is not completed yet
    if (trackers[x].active && trackers[x].atNode && (trackers[x].serial == nodeSerial)) return;

  bool held = inputDown[nodeInput];
  if (nodeConsumed) {
    if (!held) leaveNode();
    return;
  }
  if (now - nodeSince < triggerTimings.sequence) return;
  if (held) {     // wait for the release, except if the action is intended to be held
    int trigger = triggerAt(node);
    if ((trigger < 0) || !triggerActionIsHold(triggers[trigger].action.cmd)) return;
  }
  commitNode();
}

void resetTriggers()
{
  for (uint8_t x = 0; x < MAX_INPUTS; x++) {
    endAction(x);
    trackers[x].active = false;
    pressSeen[x] = false;
  }
  leaveNode();
  generation++;
}

void pauseTriggers(bool pause)
{
  resetTriggers();
  paused = pause;
}

bool triggerExpects(uint8_t input)
{
  return node.depth && continuesWith(node, input);
}
