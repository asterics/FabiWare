/*
   FabiWare - AsTeRICS Foundation
   For more info please visit: https://www.asterics-foundation.org

   Module: reporting.h - implementation of serial reports

   This program is free software; you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; See the GNU General Public License:
   http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _REPORTING_H_
#define _REPORTING_H_

#include <Arduino.h>

#define PROTOCOL_VERSION       3      // increase if the AT command protocol changes in an incompatible way
#define REPORT_MIN_INTERVAL   50      // minimum time between two live reports (ms)
#define REPORT_MAX_INTERVAL  500      // maximum time between two live reports, also if nothing changes (ms)

/**
   extern declaration of static variables
   which shall be accessed from other modules
*/
extern uint8_t reportPorts;     // connections with active live reports, see console.h

/** 
 * @brief Print current to given stream
 * @param S Stream to send the AT commands to; in our case console or a File
 */
void printCurrentProfile(Stream *S);

/** 
 * @brief Print global settings to given stream
 * @param S Stream to send the AT commands to; in our case console or a File
 */
void printGlobalSettings(Stream *S);

/**
   @name reportValues
   @brief prints the current live state (profile, active inputs, sensor values) if it has changed, see AT SR.
          e.g.  LIVE {"t":12345,"profile":0,"in":["b1"],"v":{"stick":[12,-3],"pressure":[512]}}
   @return none
*/
void reportValues();

/**
   @name reportInput
   @brief reports that an input was activated or released (if live reports are active), so that also very short activities are visible.
          e.g.  EVENT {"t":12345,"in":"b1","s":1}
   @return none
*/
void reportInput(uint8_t index, bool active, uint32_t now);

/**
   @name reportTrigger
   @brief reports that the conditions of a trigger were met (if live reports are active).
          e.g.  EVENT {"t":12345,"tr":"press(b1,2) > press(up)"}
   @return none
*/
void reportTrigger(uint8_t index);

/**
   @name reportCapabilities
   @brief prints a description of the device and all available input sources as JSON object (AT ID)
   @return none
*/
void reportCapabilities();
#endif
