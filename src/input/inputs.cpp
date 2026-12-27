/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: inputs.cpp - registry of all digital inputs

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "inputs.h"
#include <string.h>
#include <strings.h>

struct Input inputs[MAX_INPUTS];
uint8_t inputCount = 0;

void clearInputs()
{
  inputCount = 0;
}

uint8_t findInput(const char *id, bool create)
{
  for (uint8_t i = 0; i < inputCount; i++)
    if (!strcasecmp(inputs[i].id, id)) return i;

  if (!create || (inputCount >= MAX_INPUTS) || !*id || (strlen(id) >= INPUT_ID_LEN)) return INPUT_NONE;

  struct Input *in = &inputs[inputCount];
  memset(in, 0, sizeof(struct Input));
  for (int i = 0; id[i]; i++)       // names are always lower case
    in->id[i] = ((id[i] >= 'A') && (id[i] <= 'Z')) ? id[i] - 'A' + 'a' : id[i];
  return inputCount++;
}

uint8_t registerInput(const char *id, const char *label, uint8_t settleMs, uint8_t lockMs, const char *supersedes)
{
  uint8_t i = findInput(id, true);
  if (i == INPUT_NONE) return i;
  inputs[i].label = label;
  inputs[i].settleMs = settleMs;
  inputs[i].lockMs = lockMs;
  inputs[i].supersedes = supersedes;
  inputs[i].present = true;
  return i;
}

bool inputPresent(const char *id)
{
  uint8_t i = findInput(id);
  return (i != INPUT_NONE) && inputs[i].present;
}

void renameAbsentInput(const char *from, const char *to)
{
  uint8_t i = findInput(from);
  if ((i == INPUT_NONE) || inputs[i].present || (strlen(to) >= INPUT_ID_LEN)) return;
  if (findInput(to) != INPUT_NONE) return;
  strcpy(inputs[i].id, to);
}

void setInput(uint8_t index, bool active, uint32_t now)
{
  if (index >= inputCount) return;
  struct Input *in = &inputs[index];

  if (active != in->raw) {
    in->raw = active;
    in->rawSince = now;
  }
  if (in->raw == in->state) return;
  if (now - in->rawSince < in->settleMs) return;
  if (in->stateSince && (now - in->stateSince < in->lockMs)) return;
  in->state = in->raw;
  in->stateSince = now ? now : 1;
  onInputEdge(index, in->state, now);
}

bool inputActive(uint8_t index)
{
  return (index < inputCount) && inputs[index].state;
}

bool inputSuperseded(uint8_t x, uint8_t strong)
{
  if ((x >= inputCount) || (strong >= inputCount) || !inputs[strong].supersedes) return false;
  return !strcmp(inputs[strong].supersedes, inputs[x].id);
}
