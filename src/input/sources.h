/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: sources.h - management of all input sources (buttons, stick, pressure sensor, ...)

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _SOURCES_H_
#define _SOURCES_H_

#include "InputSource.h"

#define MAX_SOURCES 8

/** Starts the sources which do not need any sensor (i.e. buttons) */
void initSources();

/** Button 1 has no function until it is released, because it was used for something else during startup */
void ignoreFirstButton();

/** true until the button was released */
bool isFirstButtonIgnored();

/** Starts the sources of all detected sensors, called as soon as core 1 has finished the sensor initialisation */
void initSensorSources();

/** True if the sensor detection has finished */
bool sourcesReady();

/** Reads all sources and reports changes via onInputEdge() */
void updateSources(uint32_t now);

/** List of all available sources */
uint8_t sourceCount();
InputSource *source(uint8_t n);

/** True if the stick must not move the mouse cursor / joystick at the moment, because stick movements
    are used for a trigger, or because of a strong sip / puff */
bool stickMovementSuspended();

#endif
