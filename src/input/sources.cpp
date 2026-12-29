/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: sources.cpp - implementation of all input sources

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "../FabiWare.h"
#include "../gpio.h"
#include "../modes.h"
#include "../sensors.h"
#include "../tone.h"
#include "../actions.h"
#include "sources.h"
#include "triggers.h"
#include "pressure_detector.h"

#define BUTTON_LOCK_TIME          20    // contact bouncing: ignore further changes for this time (ms)
#define STICK_SETTLE_TIME         25    // stick direction must be stable for this time (ms)
#define STICK_TRIGGER_THRESHOLD  200    // minimum stick movement if directions are used while the stick is in mouse / joystick mode
#define STICK_SUSPEND_TIME       200    // stick movement remains suspended for this time (ms), so that the stick can return
#define RELEASE_TIME              50    // the ignored button has to be released for this time (ms)
#define MAX_BUTTONS                8    // physical buttons + buttons of an I2C addon

static PressureDetector pressureDetector;
static bool firstButtonIgnored = false;     // see ignoreFirstButton()
static uint32_t firstButtonTime = 0;        // last time when it was pressed

/**
   Buttons connected to GPIO pins. Buttons of an I2C addon can be used in parallel.
*/
class ButtonSource : public InputSource {
public:
  ButtonSource() : InputSource("buttons", "buttons", "Buttons // Taster") {}
  bool available() override { return true; }

  void begin() override {
    static const char *const ids[] = {"b1", "b2", "b3", "b4", "b5"};
    static const char *const labels[] = {"Button 1 // Taster 1", "Button 2 // Taster 2", "Button 3 // Taster 3", "Button 4 // Taster 4", "Button 5 // Taster 5"};
    static_assert(NUMBER_OF_PHYSICAL_BUTTONS <= sizeof(ids) / sizeof(ids[0]), "please add names for all buttons");
    for (int i = 0; i < NUMBER_OF_PHYSICAL_BUTTONS; i++) addInput(ids[i], labels[i], 0, BUTTON_LOCK_TIME);
  }

  void update(uint32_t now) override {
    for (int i = 0; i < NUMBER_OF_PHYSICAL_BUTTONS; i++) {
      bool pressed = currentState.I2CButtonStates & (1 << i);
      #ifdef DEBUG_LOCK_GPIO     // GPIO is used for serial debug output
        if (input_map[i] != DEBUG_LOCK_GPIO)
      #endif
      pressed |= (digitalRead(input_map[i]) == LOW);
      if (!i && firstButtonIgnored) {
        if (pressed) firstButtonTime = now;
        else if (now - firstButtonTime >= RELEASE_TIME) firstButtonIgnored = false;
        pressed = false;
      }
      setInput(input(i), pressed, now);
    }
  }
};

/**
   Additional buttons of the generic FABI I2C addon
*/
class AddonButtonSource : public InputSource {
public:
  AddonButtonSource() : InputSource("addon", "buttons", "Addon buttons // Zusätzliche Taster") {}
  const char *hardware() const override { return "FABI I2C Addon"; }
  bool available() override { return buttonSensorAvailable(); }

  void begin() override {
    static const char *const ids[MAX_BUTTONS] = {"b1", "b2", "b3", "b4", "b5", "b6", "b7", "b8"};
    static const char *const labels[MAX_BUTTONS] = {"Button 1 // Taster 1", "Button 2 // Taster 2", "Button 3 // Taster 3", "Button 4 // Taster 4",
                                                    "Button 5 // Taster 5", "Button 6 // Taster 6", "Button 7 // Taster 7", "Button 8 // Taster 8"};
    for (int i = NUMBER_OF_PHYSICAL_BUTTONS; i < MAX_BUTTONS; i++) addInput(ids[i], labels[i], 0, BUTTON_LOCK_TIME);
  }

  void update(uint32_t now) override {
    for (int i = 0; i < inputTotal(); i++)
      setInput(input(i), currentState.I2CButtonStates & (1 << (NUMBER_OF_PHYSICAL_BUTTONS + i)), now);
  }
};

#ifndef FLIPMOUSE
/**
   FABI with an analog joystick module: the I2C pins are used for two more buttons
*/
class PinButtonSource : public InputSource {
public:
  PinButtonSource() : InputSource("sidebuttons", "buttons", "Side buttons // Seitliche Taster") {}
  bool available() override { return currentState.useI2CasGPIO; }

  void begin() override {
    addInput("bl", "Button left // Taster links", 0, BUTTON_LOCK_TIME);
    addInput("br", "Button right // Taster rechts", 0, BUTTON_LOCK_TIME);
  }

  void update(uint32_t now) override {
    setInput(input(0), digitalRead(PIN_WIRE1_SDA_) == LOW, now);
    setInput(input(1), digitalRead(PIN_WIRE1_SCL_) == LOW, now);
  }
};
#endif

/**
   Stick (force sensor or analog joystick): x/y values for controlling the mouse cursor or a joystick (see modes.cpp)
   and 4 directions which can be used in triggers.
   In stick mode "alternative actions", the directions are always active. In all other modes they are active
   only as continuation of a sequence (e.g. strong sip, then up); the mouse cursor does not move in the meantime.
*/
class StickSource : public InputSource {
public:
  StickSource() : InputSource("stick", "stick", "Stick") {}

  const char *hardware() const override {
    switch (getForceSensorType()) {
      case FORCE_NAU7802: return "NAU7802";
      case FORCE_FABI_GENERIC: return "FABI I2C Addon";
      default: return "InternalADC";
    }
  }
  bool available() override { return getForceSensorType() != FORCE_NONE; }

  void begin() override {
    addInput("up", "Stick up // Stick rauf", STICK_SETTLE_TIME);
    addInput("down", "Stick down // Stick runter", STICK_SETTLE_TIME);
    addInput("left", "Stick left // Stick links", STICK_SETTLE_TIME);
    addInput("right", "Stick right // Stick rechts", STICK_SETTLE_TIME);
  }

  void update(uint32_t now) override {
    bool alternative = profileSettings.stickMode == STICKMODE_ALTERNATIVE;
    bool always = learnModeActive() || (alternative && !pressureDetector.busy());
    int threshold = alternative ? 0 : STICK_TRIGGER_THRESHOLD;
    int x = currentState.x, y = currentState.y;

    // use only the main direction, except for alternative actions where e.g. "up" and "left" can be active together
    if (!alternative || !always || learnModeActive()) {
      if (abs(x) > abs(y)) y = 0;
      else x = 0;
    }

    bool directions[4] = {y < -threshold, y > threshold, x < -threshold, x > threshold};
    bool inUse = false;
    for (int i = 0; i < 4; i++) {
      bool expected = triggerExpects(input(i));
      setInput(input(i), directions[i] && (always || expected || inputActive(input(i))), now);
      inUse |= expected || inputActive(input(i));
    }
    if (inUse || learnModeActive() || pressureDetector.busy()) {
      suspended = true;
      suspendedSince = now;
    }
    else if (now - suspendedSince > STICK_SUSPEND_TIME) suspended = false;
  }

  bool movementSuspended() const { return suspended; }

  uint8_t channelCount() const override { return 2; }
  const struct ChannelInfo *channels() const override {
    static const struct ChannelInfo info[] = {{"x", "horizontal", -1024, 1024}, {"y", "vertical // vertikal", -1024, 1024}};
    return info;
  }
  int channelValue(uint8_t channel) const override { return channel ? currentState.yRaw : currentState.xRaw; }

  uint8_t paramCount() const override { return 11; }
  const struct ParamInfo *params() const override {
    static const struct ParamInfo info[] = {
      {"MM", "Stick mode // Verwendung des Sticks", 0, 4},
      {"AX", "Horizontal sensitivity // Sensitivität horizontal", 0, 255},
      {"AY", "Vertical sensitivity // Sensitivität vertikal", 0, 255},
      {"DX", "Horizontal deadzone // Deadzone horizontal", 0, 1000},
      {"DY", "Vertical deadzone // Deadzone vertikal", 0, 1000},
      {"MS", "Maximum speed // Maximale Geschwindigkeit", 0, 100},
      {"AC", "Acceleration // Beschleunigung", 0, 100},
      {"RO", "Orientation // Orientierung", 0, 270},
      {"FX", "Flip X // X spiegeln", 0, 1},
      {"FY", "Flip Y // Y spiegeln", 0, 1},
      {"SB", "Sensor profile // Sensor-Profil", 0, 7}};
    return info;
  }

private:
  bool suspended = false;
  uint32_t suspendedSince = 0;
};

/**
   Pressure sensor: sip, puff, strong sip and strong puff
*/
class PressureSource : public InputSource {
public:
  PressureSource() : InputSource("pressure", "pressure", "Sip and puff // Saug-Puste-Steuerung") {}

  const char *hardware() const override {
    switch (getPressureSensorType()) {
      case PRESSURE_DPS310: return "DPS310";
      case PRESSURE_MPRLS: return "MPRLS";
      case PRESSURE_FABI_GENERIC: return "FABI I2C Addon";
      default: return "InternalADC";
    }
  }
  bool available() override { return getPressureSensorType() != PRESSURE_NONE; }

  void begin() override {
    addInput("sip", "Sip // Ansaugen");
    addInput("puff", "Puff // Pusten");
    addInput("strongsip", "Strong sip // Starkes Ansaugen", 0, 0, "sip");
    addInput("strongpuff", "Strong puff // Starkes Pusten", 0, 0, "puff");
  }

  void update(uint32_t now) override {
    struct PressureThresholds t = {profileSettings.ts, profileSettings.tp, profileSettings.ss, profileSettings.sp};
    switch (pressureDetector.update(currentState.pressure, t)) {
      case PRESSURE_EVENT_SIP: makeTone(TONE_INDICATE_SIP, 0); break;
      case PRESSURE_EVENT_PUFF: makeTone(TONE_INDICATE_PUFF, 0); break;
      case PRESSURE_EVENT_STRONGSIP: makeTone(TONE_ENTER_STRONGSIP, 0); break;
      case PRESSURE_EVENT_STRONGPUFF: makeTone(TONE_ENTER_STRONGPUFF, 0); break;
      default: break;
    }
    setInput(input(0), pressureDetector.sip, now);
    setInput(input(1), pressureDetector.puff, now);
    setInput(input(2), pressureDetector.strongSip, now);
    setInput(input(3), pressureDetector.strongPuff, now);
  }

  uint8_t channelCount() const override { return 1; }
  const struct ChannelInfo *channels() const override {
    static const struct ChannelInfo info[] = {{"p", "Pressure // Druck", 0, 1023}};
    return info;
  }
  int channelValue(uint8_t channel) const override { (void)channel; return currentState.pressure; }

  uint8_t paramCount() const override { return 4; }
  const struct ParamInfo *params() const override {
    static const struct ParamInfo info[] = {
      {"TS", "Sip threshold // Schwellenwert Saugen", 0, 512},
      {"SS", "Strong sip threshold // Schwellenwert Saugen stark", 0, 512},
      {"TP", "Puff threshold // Schwellenwert Pusten", 512, 1023},
      {"SP", "Strong puff threshold // Schwellenwert Pusten stark", 512, 1023}};
    return info;
  }
};


static ButtonSource buttonSource;
static AddonButtonSource addonButtonSource;
#ifndef FLIPMOUSE
static PinButtonSource pinButtonSource;
#endif
static PressureSource pressureSource;
static StickSource stickSource;

// all supported sources which depend on connected sensors: add new sensors here!
// (pressure before stick, because the stick depends on strong sip / puff)
static InputSource *const sensorSources[] = {
  &addonButtonSource,
  #ifndef FLIPMOUSE
    &pinButtonSource,
  #endif
  &pressureSource,
  &stickSource
};

static InputSource *activeSources[MAX_SOURCES];
static uint8_t activeCount = 0;
static bool ready = false;

static void startSource(InputSource *s)
{
  if ((activeCount >= MAX_SOURCES) || !s->available()) return;
  s->begin();
  activeSources[activeCount++] = s;
}

void ignoreFirstButton()
{
  firstButtonIgnored = true;
  firstButtonTime = millis();
}

bool isFirstButtonIgnored() { return firstButtonIgnored; }

void initSources()
{
  startSource(&buttonSource);
}

void initSensorSources()
{
  for (InputSource *s : sensorSources) startSource(s);
  ready = true;
}

bool sourcesReady() { return ready; }

void updateSources(uint32_t now)
{
  for (uint8_t i = 0; i < activeCount; i++) activeSources[i]->update(now);
}

uint8_t sourceCount() { return activeCount; }
InputSource *source(uint8_t n) { return activeSources[n]; }

bool stickMovementSuspended() { return stickSource.movementSuspended(); }
