/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: InputSource.h - base class for everything the user can interact with

  How to add a new sensor:
  1. derive a class from InputSource (see sources.cpp for examples)
     - available(): was the sensor detected?
     - begin():     announce the inputs using addInput(), e.g. addInput("tilt-left", "Tilt left // Nach links neigen")
     - update():    read the sensor and call setInput() for every input
     - channels() / params(): optional live values and settings (AT commands), shown by the WebGUI
  2. add an object of this class to the list in sources.cpp
  The inputs can then be used in triggers (AT TR), appear in the answer of AT ID and in the live reports,
  and the WebGUI offers them without any change.

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _INPUTSOURCE_H_
#define _INPUTSOURCE_H_

#include "inputs.h"

#define MAX_INPUTS_PER_SOURCE 16

// analog live value
struct ChannelInfo {
  const char *id;
  const char *label;      // "english // german"
  int min, max;
};

// setting which can be changed with an AT command
struct ParamInfo {
  const char *cmd;        // AT command without "AT", e.g. "TS"
  const char *label;      // "english // german"
  int min, max;
};

class InputSource {
public:
  InputSource(const char *id, const char *type, const char *label) : id(id), type(type), label(label) {}
  virtual ~InputSource() {}

  const char *const id;       // unique name, e.g. "stick"
  const char *const type;     // the WebGUI has special views for "buttons", "stick" and "pressure"; others get a generic view
  const char *const label;    // "english // german"

  /** Name of the detected hardware */
  virtual const char *hardware() const { return "GPIO"; }
  virtual bool available() = 0;
  virtual void begin() = 0;
  /** Called every UPDATE_INTERVAL milliseconds */
  virtual void update(uint32_t now) = 0;

  virtual uint8_t channelCount() const { return 0; }
  virtual const struct ChannelInfo *channels() const { return 0; }
  virtual int channelValue(uint8_t channel) const { (void)channel; return 0; }
  virtual uint8_t paramCount() const { return 0; }
  virtual const struct ParamInfo *params() const { return 0; }

  uint8_t inputTotal() const { return total; }
  /** Index (see inputs.h) of the n-th input of this source */
  uint8_t input(uint8_t n) const { return list[n]; }

protected:
  uint8_t addInput(const char *inputId, const char *inputLabel, uint8_t settleMs = 0, uint8_t lockMs = 0, const char *supersedes = 0)
  {
    if (total >= MAX_INPUTS_PER_SOURCE) return INPUT_NONE;
    uint8_t i = registerInput(inputId, inputLabel, settleMs, lockMs, supersedes);
    if (i != INPUT_NONE) list[total++] = i;
    return i;
  }

private:
  uint8_t list[MAX_INPUTS_PER_SOURCE];
  uint8_t total = 0;
};

#endif
