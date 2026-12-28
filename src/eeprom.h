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

  /001/00, /001/01 ...   slots, numbered without gaps (= order of the slots). Text files: the first line is the name,
                         the following lines are AT commands
  /001/globals           settings which are valid for all slots (AT commands)
  /sounds/slot0 ...      voice messages of the slots (wav), see tone.h
  /lastslot              number of the slot which was active before sleep mode
  /ir/00, /ir/01 ...     infrared commands: struct irCommandHeader and the times between the edges (16 bit each)
  /revision.bin          firmware version which has created the file system
*/
#ifndef _EEPROM_H_
#define _EEPROM_H_

#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>

#define MAX_NAME_LEN      15              // buffer size for the name of a slot or an infrared command
#define MAX_SLOTS         10
#define MAX_SLOTNAME_LEN  (MAX_NAME_LEN - 2)
#define MAX_IRCOMMANDS    20

/** data for one IR command */
struct irCommandHeader {
  char irName[MAX_NAME_LEN];
  uint16_t edges;
};

enum StorageResult { STORAGE_OK, STORAGE_ERR_NOT_FOUND, STORAGE_ERR_EXISTS, STORAGE_ERR_NAME, STORAGE_ERR_FULL };

/** Prepares the file system. Saves the current settings as first slot if there is none. */
void initStorage();

/** Number of stored slots */
uint8_t slotCount();

/** Number of the slot with this name, or -1 */
int8_t findSlot(const char *name);

/** Names have up to MAX_SLOTNAME_LEN bytes and no spaces at the beginning or end */
bool validSlotName(const char *name);

/** Saves the current settings. Overwrites the slot with this name, or adds a new one. */
enum StorageResult saveSlot(const char *name);

/** Activates a stored slot, optionally with the tone for its number */
bool loadSlot(uint8_t nr, bool playTone);

/** Remembers the active slot while the device sleeps */
void saveLastActiveSlot();
bool loadLastActiveSlot();

/** Changes the order: the slot gets the number "to", the slots in between move by one position */
enum StorageResult moveSlot(int from, int to);

/** Changes the name, also in the actions of all slots which load this slot (AT LO) */
enum StorageResult renameSlot(int nr, const char *name);

/** Deletes a slot. If it is active, its number then belongs to the next (or the last) slot, which has to be loaded. */
enum StorageResult deleteSlot(const char *name);
void deleteAllSlots();

/** Prints the names of all slots */
void listSlots();

/** Prints the content of all slots */
void printAllSlots();

/** Infrared commands: timings are the times between the edges */
void saveIRCommand(const char *name, uint16_t *timings, uint16_t edges);
uint16_t readIRCommand(const char *name, uint16_t *timings, uint16_t maxEdges);   // returns the number of edges, 0 = not found
bool deleteIRCommand(const char *name);
void deleteAllIRCommands();
void listIRCommands();

#endif
