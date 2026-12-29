/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: eeprom.h - implementation of the storage management (now in flash filesystem), header

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

/*
  Files in the flash memory:

  /001/00, /001/01 ...   profiles, numbered without gaps (= order of the profiles). Text files: the first line is the name,
                         the following lines are AT commands
  /001/globals           settings which are valid for all profiles (AT commands)
  /sounds/profile0 ...   voice messages of the profiles (wav), see tone.h
  /lastprofile           number of the profile which was active before sleep mode
  /pairings              names and rules (preferred, blocked) of the paired Bluetooth devices, see pairings.h
  /btkeys                copy of the keys of the paired Bluetooth devices, restored after a firmware update, see pairings.h
  /btjoystick            1: joystick via Bluetooth is switched on, see blejoystick.h
  /ir/00, /ir/01 ...     infrared commands: struct irCommandHeader and the times between the edges (16 bit each)
  /revision.bin          firmware version which has created the file system
*/
#ifndef _EEPROM_H_
#define _EEPROM_H_

#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>

#define MAX_NAME_LEN      15              // buffer size for the name of an infrared command (part of the file format)
#define MAX_PROFILES         10
#define MAX_PROFILENAME_LEN  40           // characters (UTF-8, up to 4 bytes each)
#define PROFILENAME_BUFFER   (MAX_PROFILENAME_LEN * 4 + 1)
#define MAX_IRCOMMANDS    20
#define PAIRINGS_FILE    "/pairings"
#define BLUETOOTH_KEYS_FILE "/btkeys"
#define BLE_JOYSTICK_FILE "/btjoystick"

/** data for one IR command */
struct irCommandHeader {
  char irName[MAX_NAME_LEN];
  uint16_t edges;
};

enum StorageResult { STORAGE_OK, STORAGE_ERR_NOT_FOUND, STORAGE_ERR_EXISTS, STORAGE_ERR_NAME, STORAGE_ERR_FULL };

/** Prepares the file system. Saves the current settings as first profile if there is none. */
void initStorage();

/** Writes a text file. The former content is replaced when the new one is complete, so that nothing is lost if the power fails.
    Needs SensorAccess, see sensors.h */
bool writeFile(const char *path, void (*printContent)(Stream *));

/** Number of stored profiles */
uint8_t profileCount();

/** Number of the profile with this name, or -1 */
int8_t findProfile(const char *name);

/** Names have up to MAX_PROFILENAME_LEN characters, no control characters and no spaces at the beginning or end */
bool validProfileName(const char *name);

/** Saves the current settings. Overwrites the profile with this name, or adds a new one. */
enum StorageResult saveProfile(const char *name);

/** Activates a stored profile, optionally with the tone for its number */
bool loadProfile(uint8_t nr, bool playTone);

/** Remembers the active profile while the device sleeps */
void saveLastActiveProfile();
bool loadLastActiveProfile();

/** Changes the order: the profile gets the number "to", the profiles in between move by one position */
enum StorageResult moveProfile(int from, int to);

/** Changes the name, also in the actions of all profiles which load this profile (AT LO) */
enum StorageResult renameProfile(int nr, const char *name);

/** Deletes a profile. If it is active, its number then belongs to the next (or the last) profile, which has to be loaded. */
enum StorageResult deleteProfile(const char *name);
void deleteAllProfiles();

/** Prints the names of all profiles */
void listProfiles();

/** Prints the content of all profiles */
void printAllProfiles();

/** Infrared commands: timings are the times between the edges */
void saveIRCommand(const char *name, uint16_t *timings, uint16_t edges);
uint16_t readIRCommand(const char *name, uint16_t *timings, uint16_t maxEdges);   // returns the number of edges, 0 = not found
bool deleteIRCommand(const char *name);
void deleteAllIRCommands();
void listIRCommands();

#endif
