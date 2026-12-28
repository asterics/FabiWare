/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: eeprom.cpp - implementation of the storage management (now in flash filesystem)

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#include "eeprom.h"
#include "actions.h"
#include "infrared.h"
#include "reporting.h"
#include "parser.h"
#include "input/triggers.h"
#include "tone.h"

#define SLOT_FOLDER     "/001"
#define IR_FOLDER       "/ir"
#define GLOBALS_FILE    SLOT_FOLDER "/globals"
#define TEMP_FILE       SLOT_FOLDER "/new"      // new content of a file until it is complete
#define LASTSLOT_FILE   "/lastslot"
#define REVISION_FILE   "/revision.bin"

#define SLOT_PARKED     99      // number of a slot file while the other ones are moved
#define STORAGE_RESERVE 16384   // free bytes which are necessary for saving a slot


//
//  Helper functions
//

static void slotPath(char *path, uint8_t nr) { snprintf(path, MAX_PATH_LEN, SLOT_FOLDER "/%02u", nr); }
static void irPath(char *path, uint8_t nr) { snprintf(path, MAX_PATH_LEN, IR_FOLDER "/%02u", nr); }

/** Number of files, which are always numbered from 0 without gaps */
static uint8_t countFiles(void (*getPath)(char *, uint8_t), uint8_t maximum)
{
  char path[MAX_PATH_LEN];
  uint8_t count = 0;
  for (; count < maximum; count++) {
    getPath(path, count);
    if (!LittleFS.exists(path)) break;
  }
  return count;
}

static bool storageFull()
{
  FSInfo info;
  return LittleFS.info(info) && (info.totalBytes - info.usedBytes < STORAGE_RESERVE);
}

/** The former content is replaced when the new one is complete, so that nothing is lost if the power fails */
static bool writeFile(const char *path, void (*printContent)(Stream *))
{
  File f = LittleFS.open(TEMP_FILE, "w");
  if (!f) return false;
  printContent(&f);
  f.close();
  return LittleFS.rename(TEMP_FILE, path);
}

/** Changes the number of a slot, including its voice message */
static void renumberSlot(uint8_t from, uint8_t to)
{
  char path[MAX_PATH_LEN], pathTo[MAX_PATH_LEN];
  slotPath(path, from);
  slotPath(pathTo, to);
  LittleFS.rename(path, pathTo);

  prepSoundFilenameSlotnum(path, from);
  prepSoundFilenameSlotnum(pathTo, to);
  LittleFS.remove(pathTo);
  if (LittleFS.exists(path)) LittleFS.rename(path, pathTo);
}

static String readSlotName(uint8_t nr)
{
  char path[MAX_PATH_LEN];
  slotPath(path, nr);
  File f = LittleFS.open(path, "r");
  if (!f) return String("");
  String name = f.readStringUntil('\n');   // the first line is the name
  name.trim();
  f.close();
  return name;
}

/** Sends all lines of a file to the parser */
static void loadATCommands(File &f)
{
  commandsFromFile = true;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() < 5) continue;       // shortest command: "AT NC"
    #ifdef DEBUG_OUTPUT_MEMORY
      DEBUG_OUT.print("Sending to parser: "); DEBUG_OUT.println(line);
    #endif
    line = line.substring(3);
    parseCommand((char *)line.c_str());
  }
  commandsFromFile = false;
}


//
//  Slots
//

uint8_t slotCount() { return countFiles(slotPath, MAX_SLOTS); }

int8_t findSlot(const char *name)
{
  uint8_t count = slotCount();
  for (uint8_t i = 0; i < count; i++)
    if (readSlotName(i).equals(name)) return i;
  return -1;
}

bool validSlotName(const char *name)
{
  size_t len = strlen(name);
  return (len > 0) && (len <= MAX_SLOTNAME_LEN) && (name[0] != ' ') && (name[len - 1] != ' ');
}

static enum StorageResult saveSlotNumber(uint8_t nr)
{
  char path[MAX_PATH_LEN];
  slotPath(path, nr);
  if (storageFull() || !writeFile(path, printCurrentSlot) || !writeFile(GLOBALS_FILE, printGlobalSettings)) return STORAGE_ERR_FULL;
  return STORAGE_OK;
}

enum StorageResult saveSlot(const char *name)
{
  if (!validSlotName(name)) return STORAGE_ERR_NAME;
  int8_t nr = findSlot(name);
  if (nr < 0) nr = slotCount();
  if (nr >= MAX_SLOTS) return STORAGE_ERR_FULL;
  strcpy(slotSettings.slotName, name);
  return saveSlotNumber(nr);
}

bool loadSlot(uint8_t nr, bool playTone)
{
  char path[MAX_PATH_LEN];
  slotPath(path, nr);
  File f = LittleFS.open(path, "r");
  if (!f) return false;

  // settings which are missing in the file must not remain from the former slot
  uint8_t sensorboard = slotSettings.sb;   // (changing the sensorboard starts a calibration)
  slotSettings = defaultSlotSettings;
  slotSettings.sb = sensorboard;
  set_IR_timeout(IR_EDGE_TIMEOUT_US);
  clearTriggers();

  String name = f.readStringUntil('\n');
  name.trim();
  snprintf(slotSettings.slotName, sizeof(slotSettings.slotName), "%s", name.c_str());
  loadATCommands(f);
  f.close();

  f = LittleFS.open(GLOBALS_FILE, "r");
  if (f) {
    loadATCommands(f);
    f.close();
  }

  currentState.actSlot = nr;
  if (playTone) makeTone(TONE_CHANGESLOT, nr);
  return true;
}

void saveLastActiveSlot()
{
  File f = LittleFS.open(LASTSLOT_FILE, "w");
  if (!f) return;
  f.print(currentState.actSlot);
  f.close();
}

bool loadLastActiveSlot()
{
  File f = LittleFS.open(LASTSLOT_FILE, "r");
  if (!f) return false;
  int nr = f.available() ? f.readStringUntil('\n').toInt() : 0;
  f.close();
  return loadSlot(nr, true);
}

/** To be called when the numbers of the slots have changed */
static void activeSlotMoved(uint8_t nr)
{
  currentState.actSlot = nr;
  if (LittleFS.exists(LASTSLOT_FILE)) saveLastActiveSlot();
}

enum StorageResult moveSlot(int from, int to)
{
  int count = slotCount();
  if ((from < 0) || (to < 0) || (from >= count) || (to >= count)) return STORAGE_ERR_NOT_FOUND;
  if (from == to) return STORAGE_OK;

  // an interrupted move is completed by repairSlots()
  int step = (to > from) ? 1 : -1;
  renumberSlot(from, SLOT_PARKED);
  for (int i = from; i != to; i += step) renumberSlot(i + step, i);
  renumberSlot(SLOT_PARKED, to);

  int active = currentState.actSlot;
  if (active == from) active = to;
  else if ((from < active) && (active <= to)) active--;
  else if ((to <= active) && (active < from)) active++;
  activeSlotMoved(active);
  return STORAGE_OK;
}

/** Copies a slot file and replaces the name of a slot in all actions which load it.
    newTitle: new name of the copied slot itself, or 0 */
static bool rewriteSlot(uint8_t nr, const char *newTitle, const char *from, const char *to)
{
  char path[MAX_PATH_LEN];
  slotPath(path, nr);
  File in = LittleFS.open(path, "r");
  File out = LittleFS.open(TEMP_FILE, "w");
  if (!in || !out) return false;

  bool changed = newTitle != 0;
  String title = in.readStringUntil('\n');
  title.trim();
  if (newTitle) out.println(newTitle);
  else out.println(title);

  while (in.available()) {
    String line = in.readStringUntil('\n');
    while (line.endsWith("\r")) line = line.substring(0, line.length() - 1);
    // "AT TR <conditions> : <action>", or "AT <action>" after "AT BM" in slots of former versions
    unsigned int start = 3;
    if (line.startsWith("AT TR ")) {
      while ((start < line.length()) && (line[start] != ':')) start++;
      do start++; while ((start < line.length()) && (line[start] == ' '));
    }
    String action = line.substring(start);
    if (renameSlotInAction(action, from, to)) {
      line = line.substring(0, start) + action;
      changed = true;
    }
    out.println(line);
  }
  in.close();
  out.close();
  return changed ? LittleFS.rename(TEMP_FILE, path) : LittleFS.remove(TEMP_FILE);
}

enum StorageResult renameSlot(int nr, const char *name)
{
  int count = slotCount();
  if ((nr < 0) || (nr >= count)) return STORAGE_ERR_NOT_FOUND;
  if (!validSlotName(name)) return STORAGE_ERR_NAME;
  String old = readSlotName(nr);
  if (old.equals(name)) return STORAGE_OK;
  if (findSlot(name) >= 0) return STORAGE_ERR_EXISTS;
  if (storageFull()) return STORAGE_ERR_FULL;

  for (int i = 0; i < count; i++)
    if (!rewriteSlot(i, (i == nr) ? name : 0, old.c_str(), name)) return STORAGE_ERR_FULL;

  // the active slot is also in RAM, maybe with changes which are not saved yet
  if (nr == currentState.actSlot) strcpy(slotSettings.slotName, name);
  renameSlotInTriggers(old.c_str(), name);
  return STORAGE_OK;
}

enum StorageResult deleteSlot(const char *name)
{
  char path[MAX_PATH_LEN];
  int8_t nr = findSlot(name);
  if (nr < 0) return STORAGE_ERR_NOT_FOUND;

  uint8_t count = slotCount();
  slotPath(path, nr);
  LittleFS.remove(path);
  prepSoundFilenameSlotnum(path, nr);
  LittleFS.remove(path);
  for (uint8_t i = nr + 1; i < count; i++) renumberSlot(i, i - 1);

  uint8_t active = currentState.actSlot;
  if ((active > nr) || (active && (active == count - 1))) active--;
  activeSlotMoved(active);
  return STORAGE_OK;
}

void deleteAllSlots()
{
  char path[MAX_PATH_LEN];
  for (uint8_t i = 0; i < MAX_SLOTS; i++) {
    slotPath(path, i);
    LittleFS.remove(path);
  }
  LittleFS.remove(GLOBALS_FILE);
  activeSlotMoved(0);
}

void listSlots()
{
  uint8_t count = slotCount();
  for (uint8_t i = 0; i < count; i++) {
    Serial.print("Slot"); Serial.print(i); Serial.print(":");
    Serial.println(readSlotName(i));
  }
}

void printAllSlots()
{
  char path[MAX_PATH_LEN];
  String globals = "";
  File f = LittleFS.open(GLOBALS_FILE, "r");
  if (f) {
    globals = f.readString();
    f.close();
  }

  uint8_t count = slotCount();
  for (uint8_t i = 0; i < count; i++) {
    slotPath(path, i);
    f = LittleFS.open(path, "r");
    if (!f) break;
    Serial.print("Slot:");
    Serial.print(f.readString());
    Serial.print(globals);      // global settings are part of every slot for the GUI
    f.close();
  }
  Serial.println("END");
}

/** Closes gaps in the numbers, which remain if the power fails while slots are moved or deleted */
static void repairSlots()
{
  char path[MAX_PATH_LEN];
  uint8_t next = 0;
  for (uint8_t i = 0; i < MAX_SLOTS; i++) {
    slotPath(path, i);
    if (!LittleFS.exists(path)) continue;
    if (i != next) renumberSlot(i, next);
    next++;
  }
  slotPath(path, SLOT_PARKED);
  if (LittleFS.exists(path) && (next < MAX_SLOTS)) renumberSlot(SLOT_PARKED, next);
}

void initStorage()
{
  LittleFS.begin();

  if (!LittleFS.exists(REVISION_FILE)) {
    makeTone(TONE_CHANGESLOT, 4);
    Serial.println("Initializing flash!");
    File f = LittleFS.open(REVISION_FILE, "w");
    if (f) {
      f.println(VERSION_STRING);
      f.close();
    } else Serial.println("file open failed");
    LittleFS.mkdir(IR_FOLDER);
  }

  repairSlots();
  if (!slotCount()) saveSlotNumber(0);    // save the default settings as first slot
}


//
//  Infrared commands
//

static struct irCommandHeader irCommand;

static uint8_t irCommandCount() { return countFiles(irPath, MAX_IRCOMMANDS); }

static String readIRName(uint8_t nr)
{
  char path[MAX_PATH_LEN];
  irPath(path, nr);
  File f = LittleFS.open(path, "r");
  if (!f) return String("");
  String name = f.readStringUntil(0);
  f.close();
  return name;
}

static int8_t findIRCommand(const char *name)
{
  uint8_t count = irCommandCount();
  for (uint8_t i = 0; i < count; i++)
    if (readIRName(i).equals(name)) return i;
  return -1;
}

bool deleteIRCommand(const char *name)
{
  char path[MAX_PATH_LEN], pathTo[MAX_PATH_LEN];
  int8_t nr = findIRCommand(name);
  if (nr < 0) return false;

  uint8_t count = irCommandCount();
  irPath(path, nr);
  LittleFS.remove(path);
  for (uint8_t i = nr + 1; i < count; i++) {
    irPath(path, i);
    irPath(pathTo, i - 1);
    LittleFS.rename(path, pathTo);
  }
  return true;
}

void deleteAllIRCommands()
{
  char path[MAX_PATH_LEN];
  for (uint8_t i = 0; i < MAX_IRCOMMANDS; i++) {
    irPath(path, i);
    LittleFS.remove(path);
  }
}

void saveIRCommand(const char *name, uint16_t *timings, uint16_t edges)
{
  char path[MAX_PATH_LEN];
  int8_t nr = findIRCommand(name);
  if (nr < 0) nr = irCommandCount();
  if ((nr >= MAX_IRCOMMANDS) || storageFull()) {
    Serial.println("IR memory full, code not saved.");
    return;
  }
  irPath(path, nr);
  File f = LittleFS.open(path, "w");
  if (!f) {
    Serial.println("file open failed");
    return;
  }
  memset(&irCommand, 0, sizeof(irCommand));
  strncpy(irCommand.irName, name, MAX_NAME_LEN - 1);
  irCommand.edges = edges;
  f.write((uint8_t *)&irCommand, sizeof(irCommand));
  f.write((uint8_t *)timings, edges * sizeof(uint16_t));
  f.close();
}

uint16_t readIRCommand(const char *name, uint16_t *timings, uint16_t maxEdges)
{
  char path[MAX_PATH_LEN];
  int8_t nr = findIRCommand(name);
  if (nr < 0) return 0;

  irPath(path, nr);
  File f = LittleFS.open(path, "r");
  if (!f) return 0;
  f.readBytes((char *)&irCommand, sizeof(irCommand));
  uint16_t edges = irCommand.edges;
  if (edges > maxEdges) edges = 0;
  f.readBytes((char *)timings, edges * sizeof(uint16_t));
  f.close();
  return edges;
}

void listIRCommands()
{
  uint8_t count = irCommandCount();
  for (uint8_t i = 0; i < count; i++) {
    Serial.print("IRCommand"); Serial.print(i); Serial.print(":");
    Serial.println(readIRName(i));
  }
}
