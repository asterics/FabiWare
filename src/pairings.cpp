/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: pairings.cpp - paired Bluetooth devices (hosts), see pairings.h

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html
*/
#include "pairings.h"

#ifndef FLIPMOUSE

#include "console.h"
#include "eeprom.h"
#include "sensors.h"

enum HostRule { HOST_ALLOWED = '-', HOST_PREFERRED = 'P', HOST_BLOCKED = 'B', HOST_REMOVED = 'R' };   // characters are used in the file

struct Host {
  struct HostAddress address;
  enum HostRule rule;
  char name[HOSTNAME_BUFFER];
};

static struct Host hosts[MAX_PAIRINGS];    // all paired hosts
static uint8_t hostCount = 0;

static struct HostAddress removedHosts[MAX_REMOVED_HOSTS];   // removed by the user, newest first
static uint8_t removedCount = 0;

static struct HostAddress oldKeyHost;      // has tried to use an unknown key
static uint32_t oldKeyTime = 0;
static bool oldKeyUsed = false;

static struct HostConnection connection;
static bool accepted = false;              // the current host may stay connected, although it is not the preferred one
static bool refused = false;               // the current connection is being closed
static bool nameRequested = false;
static uint32_t connectionStart = 0;
static bool waitForPreferred = false;      // only the preferred host may connect
static uint32_t waitStart = 0;
static bool pairingMode = false;           // only new hosts may connect
static uint32_t pairingModeStart = 0;
static uint32_t pairingCompleteTime = 0;

// hosts which should not return immediately, see REFUSED_HOST_TIME
#define MAX_REFUSED_HOSTS 4
static struct { bool used; struct HostAddress address; uint32_t time; } refusedHosts[MAX_REFUSED_HOSTS];


static bool sameAddress(const struct HostAddress *a, const struct HostAddress *b)
{
  return (a->type == b->type) && !memcmp(a->bytes, b->bytes, sizeof(a->bytes));
}

static struct Host *findHost(const struct HostAddress *address)
{
  for (uint8_t i = 0; i < hostCount; i++)
    if (sameAddress(&hosts[i].address, address)) return &hosts[i];
  return 0;
}

// --- log for troubleshooting ---
#define LOG_SIZE 60
static struct { uint32_t time; const char *event; uint32_t value; } eventLog[LOG_SIZE];
static volatile uint16_t logCount = 0;

void logPairingEvent(const char *event, uint32_t value)
{
  uint16_t index = logCount++ % LOG_SIZE;
  eventLog[index].time = millis();
  eventLog[index].value = value;
  eventLog[index].event = event;
}

static void printLog()
{
  uint16_t end = logCount;
  for (uint16_t i = (end > LOG_SIZE) ? end - LOG_SIZE : 0; i != end; i++) {
    const auto &e = eventLog[i % LOG_SIZE];
    console.print(e.time); console.print(" "); console.print(e.event); console.print(" "); console.println(e.value);
  }
  console.println("OK");
}

static int8_t findRemovedHost(const struct HostAddress *address)
{
  for (uint8_t i = 0; i < removedCount; i++)
    if (sameAddress(&removedHosts[i], address)) return i;
  return -1;
}

/** @return true if the host was in the list */
static bool forgetRemovedHost(const struct HostAddress *address)
{
  int8_t index = findRemovedHost(address);
  if (index < 0) return false;
  removedCount--;
  memmove(&removedHosts[index], &removedHosts[index + 1], (removedCount - index) * sizeof(removedHosts[0]));
  return true;
}

static void addRemovedHost(const struct HostAddress *address)
{
  forgetRemovedHost(address);
  if (removedCount < MAX_REMOVED_HOSTS) removedCount++;    // otherwise the oldest one is dropped
  memmove(&removedHosts[1], &removedHosts[0], (removedCount - 1) * sizeof(removedHosts[0]));
  removedHosts[0] = *address;
}

/** Text of an address: type (1 digit) and 12 hex digits, e.g. "0-A1B2C3D4E5F6" */
#define ADDRESS_LEN 14

static void printAddress(Stream *S, const struct HostAddress *address)
{
  char text[ADDRESS_LEN + 1];
  const uint8_t *b = address->bytes;
  snprintf(text, sizeof(text), "%u-%02X%02X%02X%02X%02X%02X", address->type % 10, b[0], b[1], b[2], b[3], b[4], b[5]);
  S->print(text);
}

static bool parseAddress(const char *text, struct HostAddress *address)
{
  if ((strlen(text) < ADDRESS_LEN) || !isdigit((uint8_t)text[0]) || (text[1] != '-')) return false;
  address->type = text[0] - '0';
  for (uint8_t i = 0; i < 6; i++) {
    char hex[3] = { text[2 + 2 * i], text[3 + 2 * i], 0 };
    if (!isxdigit((uint8_t)hex[0]) || !isxdigit((uint8_t)hex[1])) return false;
    address->bytes[i] = strtol(hex, 0, 16);
  }
  return true;
}

/** Names are sent by other devices: they must not contain anything that damages the file or the report (JSON) */
static void copyName(char *to, const char *from)
{
  size_t len = 0;
  for (; *from && (len < HOSTNAME_BUFFER - 1); from++) {
    uint8_t c = *from;
    if ((c < ' ') || (c == 0x7f)) continue;
    to[len++] = (c == '"') ? '\'' : (c == '\\') ? '/' : c;
  }
  // the last UTF-8 character can be incomplete
  size_t start = len;
  while (start && ((to[start - 1] & 0xC0) == 0x80)) start--;
  if (start && ((uint8_t)to[start - 1] >= 0xC0)) {
    uint8_t first = to[start - 1];
    size_t expected = (first >= 0xF0) ? 4 : (first >= 0xE0) ? 3 : 2;
    if (len - (start - 1) < expected) len = start - 1;
  } else len = start ? len : 0;
  while (len && (to[len - 1] == ' ')) len--;
  to[len] = 0;
}

/** Reads the current pairings, known rules and names are kept */
static void refreshHosts()
{
  static struct Host updated[MAX_PAIRINGS];
  struct HostAddress addresses[MAX_PAIRINGS];
  uint8_t count = btGetPairings(addresses, MAX_PAIRINGS);
  for (uint8_t i = 0; i < count; i++) {
    struct Host *known = findHost(&addresses[i]);
    if (known) updated[i] = *known;
    else {
      updated[i].address = addresses[i];
      updated[i].rule = HOST_ALLOWED;
      updated[i].name[0] = 0;
    }
  }
  memcpy(hosts, updated, sizeof(hosts));
  hostCount = count;
}

/** One line for each host: address, rule, name */
static void printHosts(Stream *S)
{
  for (uint8_t i = 0; i < hostCount; i++) {
    printAddress(S, &hosts[i].address);
    S->print(" "); S->print((char)hosts[i].rule);
    S->print(" "); S->println(hosts[i].name);
  }
  for (uint8_t i = 0; i < removedCount; i++) {
    printAddress(S, &removedHosts[i]);
    S->print(" "); S->println((char)HOST_REMOVED);
  }
}

static bool saveHosts()
{
  SensorAccess access;
  return writeFile(PAIRINGS_FILE, printHosts);
}

static void loadHosts()
{
  hostCount = removedCount = 0;
  File f = LittleFS.open(PAIRINGS_FILE, "r");
  if (!f) return;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    struct HostAddress address;
    if ((line.length() < ADDRESS_LEN + 2) || !parseAddress(line.c_str(), &address)) continue;
    char rule = line[ADDRESS_LEN + 1];
    if (rule == HOST_REMOVED) {
      if (removedCount < MAX_REMOVED_HOSTS) removedHosts[removedCount++] = address;
      continue;
    }
    if (hostCount >= MAX_PAIRINGS) continue;
    struct Host *host = &hosts[hostCount];
    host->address = address;
    host->rule = (rule == HOST_PREFERRED) ? HOST_PREFERRED : (rule == HOST_BLOCKED) ? HOST_BLOCKED : HOST_ALLOWED;
    copyName(host->name, (line.length() > ADDRESS_LEN + 3) ? line.c_str() + ADDRESS_LEN + 3 : "");
    hostCount++;
  }
  f.close();
}

// --- copy of the keys of the Bluetooth library ---
// File: KEYS_FILE_HEADER, then for each item: number, length (1 byte each), data

#define KEYS_FILE_HEADER "BT1"

static uint32_t copyHash = 0;              // of the items in the file
static uint32_t currentHash = 0;           // of the items of the Bluetooth library, calculated step by step
static uint8_t  checkedItem = 0;
static uint32_t lastCheck = 0;

#define HASH_START 2166136261u             // FNV-1a

static uint32_t addToHash(uint32_t hash, uint8_t item, const uint8_t *data, uint8_t length)
{
  if (!length) return hash;
  hash = (hash ^ item) * 16777619u;
  hash = (hash ^ length) * 16777619u;
  while (length--) hash = (hash ^ *data++) * 16777619u;
  return hash;
}

static void printKeys(Stream *S)
{
  uint8_t data[BT_ITEM_SIZE];
  copyHash = HASH_START;
  S->print(KEYS_FILE_HEADER);
  for (uint8_t item = 0; item < BT_ITEM_COUNT; item++) {
    uint8_t length = btGetItem(item, data);
    if (!length) continue;
    S->write(item); S->write(length); S->write(data, length);
    copyHash = addToHash(copyHash, item, data, length);
  }
}

static void copyKeys()
{
  uint8_t data[BT_ITEM_SIZE];
  if (!btGetItem(BT_ITEM_ROOT_KEY, data)) return;       // not created yet
  SensorAccess access;
  if (!writeFile(BLUETOOTH_KEYS_FILE, printKeys)) copyHash = 0;
  logPairingEvent("keys copied");
}

/** Copies the keys if they have changed. Only one item is checked at a time, so that nothing else is delayed */
static void checkKeys(uint32_t now)
{
  if (now - lastCheck < CHECK_KEYS_INTERVAL) return;
  lastCheck = now;
  if (!checkedItem) currentHash = HASH_START;
  uint8_t data[BT_ITEM_SIZE];
  currentHash = addToHash(currentHash, checkedItem, data, btGetItem(checkedItem, data));
  if (++checkedItem < BT_ITEM_COUNT) return;
  checkedItem = 0;
  if (currentHash != copyHash) copyKeys();
}

/** Reads the file and calculates its hash
    @param restore  also stores the items for the Bluetooth library
    @return false if the file does not exist or is damaged */
static bool readKeys(bool restore)
{
  uint8_t data[BT_ITEM_SIZE], rootKey[BT_ITEM_SIZE];
  uint8_t rootKeyLength = 0;
  char header[sizeof(KEYS_FILE_HEADER)] = "";
  copyHash = HASH_START;
  File f = LittleFS.open(BLUETOOTH_KEYS_FILE, "r");
  if (!f) return false;
  f.readBytes(header, sizeof(header) - 1);
  bool valid = !strcmp(header, KEYS_FILE_HEADER);
  while (valid && f.available()) {
    int item = f.read(), length = f.read();
    valid = (item >= 0) && (item < BT_ITEM_COUNT) && (length > 0) && (length <= BT_ITEM_SIZE) && ((int)f.readBytes((char *)data, length) == length);
    if (!valid) break;
    copyHash = addToHash(copyHash, item, data, length);
    if (item == BT_ITEM_ROOT_KEY) memcpy(rootKey, data, rootKeyLength = length);
    else if (restore) btRestoreItem(item, data, length);
  }
  f.close();
  // the root key is the last one: if the power fails before, everything is restored again at the next start
  if (restore && rootKeyLength) btRestoreItem(BT_ITEM_ROOT_KEY, rootKey, rootKeyLength);
  return valid && rootKeyLength;
}

void restorePairings()
{
  uint8_t data[BT_ITEM_SIZE];
  bool erased = !btGetItem(BT_ITEM_ROOT_KEY, data);     // otherwise the library has its own, current data
  if (!readKeys(false)) {
    copyHash = 0;                          // creates a new copy
    return;
  }
  if (!erased) return;
  SensorAccess access;                     // the flash memory is written
  readKeys(true);
  btItemsRestored();
  logPairingEvent("keys restored after firmware update");
}

static struct Host *preferredHost()
{
  for (uint8_t i = 0; i < hostCount; i++)
    if (hosts[i].rule == HOST_PREFERRED) return &hosts[i];
  return 0;
}

static void startWaiting(uint32_t now)
{
  waitForPreferred = preferredHost() != 0;
  waitStart = now;
}

static void rememberRefusedHost(const struct HostAddress *address, uint32_t now)
{
  uint8_t index = 0;                       // same host, otherwise a free or the oldest entry
  for (uint8_t i = 0; i < MAX_REFUSED_HOSTS; i++) {
    if (refusedHosts[i].used && sameAddress(&refusedHosts[i].address, address)) { index = i; break; }
    if (!refusedHosts[index].used) continue;
    if (!refusedHosts[i].used || (now - refusedHosts[i].time > now - refusedHosts[index].time)) index = i;
  }
  refusedHosts[index].used = true;
  refusedHosts[index].address = *address;
  refusedHosts[index].time = now;
}

static bool wasRefused(const struct HostAddress *address, uint32_t now)
{
  for (const auto &r : refusedHosts)
    if (r.used && sameAddress(&r.address, address)) return now - r.time < REFUSED_HOST_TIME;
  return false;
}

/** Closes the current connection
    @param reason    for the log
    @param remember  also refuse the host if it returns immediately */
static void refuseHost(const char *reason, bool remember, uint32_t now)
{
  logPairingEvent(reason);
  if (remember) rememberRefusedHost(&connection.address, now);
  refused = true;
  accepted = false;
  btDisconnect();
}

static void startPairingMode(uint32_t now)
{
  pairingMode = true;
  pairingModeStart = now;
  waitForPreferred = false;
  if ((connection.state == BT_PAIRED_HOST) && !refused) refuseHost("refused: pairing mode started", true, now);
}

static void stopPairingMode(uint32_t now)
{
  if (!pairingMode) return;
  pairingMode = false;
  startWaiting(now);
}

void initPairings()
{
  btInitPairings();
  loadHosts();
  refreshHosts();
  memset(&connection, 0, sizeof(connection));
  memset(refusedHosts, 0, sizeof(refusedHosts));
  accepted = refused = pairingMode = oldKeyUsed = false;
  checkedItem = 0;
  startWaiting(millis());
}

/** Is this host allowed to stay connected? */
static bool mayStay(const struct Host *host)
{
  if (host->rule == HOST_BLOCKED) return false;
  return accepted || !waitForPreferred || (host->rule == HOST_PREFERRED);
}

/** Is the current host connected because of a former pairing, instead of being paired by the user now? */
static bool usesFormerPairing(uint32_t now)
{
  if (connection.pairingStored) return false;
  if (wasRefused(&connection.address, now)) return true;
  if (connection.pairingStarted) return connection.pairingComplete && (now - pairingCompleteTime >= STORE_PAIRING_TIME);
  if (connection.keyRequested) return true;
  return (connection.state == BT_PAIRED_HOST) && (now - connectionStart >= UNUSED_CONNECTION_TIME);
}

/** Is the current host paired, but the pairing could not be stored? */
static bool isTemporaryHost()
{
  return (connection.state == BT_UNKNOWN_HOST) && connection.pairingComplete && !refused;
}

static void readHostName(uint32_t now)
{
  if (nameRequested || (now - connectionStart < READ_HOSTNAME_DELAY)) return;
  nameRequested = true;
  btReadHostName();
}

void updatePairings(uint32_t now)
{
  checkKeys(now);
  if (pairingMode && (now - pairingModeStart >= PAIRING_MODE_TIME)) stopPairingMode(now);
  if (waitForPreferred && (now - waitStart >= PREFERRED_HOST_TIME)) waitForPreferred = false;

  uint16_t formerNumber = connection.number;
  btGetConnection(&connection);

  if ((connection.number != formerNumber) || (connection.state == BT_DISCONNECTED)) {
    if (accepted) startWaiting(now);       // (not after refusing a host, otherwise the time would never end)
    accepted = refused = nameRequested = false;
    connectionStart = now;
  }
  if (!connection.pairingComplete) pairingCompleteTime = now;
  if ((connection.state == BT_DISCONNECTED) || refused) return;

  struct Host *host = findHost(&connection.address);
  bool removed = !host && (findRemovedHost(&connection.address) >= 0);
  bool returned = (pairingMode || removed) && wasRefused(&connection.address, now);
  if ((removed && returned) || ((connection.state == BT_UNKNOWN_HOST) && connection.keyRequested && !connection.pairingStarted)) {
    oldKeyHost = connection.address;
    oldKeyTime = now;
    oldKeyUsed = true;
  }
  if (connection.state == BT_CONNECTING) {
    // known addresses are refused as soon as possible, because no other host can connect in the meantime
    if (returned) refuseHost("refused: returned too early", true, now);
    return;
  }
  if ((pairingMode || removed) && usesFormerPairing(now)) {
    refuseHost(connection.keyRequested ? "refused: old key" : "refused: known host", true, now);
    return;
  }
  if (connection.state == BT_UNKNOWN_HOST) {
    accepted = true;                       // pairing a new host is always possible
    if (isTemporaryHost()) readHostName(now);
    return;
  }

  if (connection.pairingStored) oldKeyUsed = false;
  if (!host) {                             // the pairing is new
    forgetRemovedHost(&connection.address);
    refreshHosts();
    logPairingEvent("pairings in database:", hostCount);
    saveHosts();
    host = findHost(&connection.address);
    if (!host) return;
  }

  if (!mayStay(host)) {
    refuseHost("refused: blocked or not preferred", false, now);
    return;
  }
  if (pairingMode && !connection.pairingStored) return;       // not finished yet
  pairingMode = false;
  accepted = true;

  readHostName(now);
  if (connection.name[0]) {
    char name[HOSTNAME_BUFFER];
    copyName(name, connection.name);
    if (*name && strcmp(name, host->name)) {
      strcpy(host->name, name);
      saveHosts();
    }
  }
}

static void reportHost(const struct Host *host, bool connected, bool stored)
{
  console.print("{\"address\":\"");
  printAddress(&console, &host->address);
  console.print("\",\"name\":\""); console.print(host->name);
  console.print("\",\"rule\":\"");
  console.print((host->rule == HOST_PREFERRED) ? "prefer" : (host->rule == HOST_BLOCKED) ? "block" : "allow");
  console.print("\",\"connected\":"); console.print(connected ? "true" : "false");
  console.print(",\"stored\":"); console.print(stored ? "true" : "false");
  console.print("}");
}

static void reportHosts()
{
  console.print("{\"devices\":[");
  for (uint8_t i = 0; i < hostCount; i++) {
    if (i) console.print(",");
    reportHost(&hosts[i], (connection.state == BT_PAIRED_HOST) && !refused && sameAddress(&connection.address, &hosts[i].address), true);
  }
  if (isTemporaryHost()) {
    struct Host host = { connection.address, HOST_ALLOWED, "" };
    copyName(host.name, connection.name);
    if (hostCount) console.print(",");
    reportHost(&host, true, false);
  }
  console.print("],\"max\":"); console.print(MAX_PAIRINGS);
  console.print(",\"pairing\":"); console.print(pairingMode ? "true" : "false");
  console.print(",\"oldKey\":\"");
  if (oldKeyUsed && (millis() - oldKeyTime < OLD_KEY_REPORT_TIME)) printAddress(&console, &oldKeyHost);
  console.print("\"");
  console.println("}");
}

static bool setRule(struct Host *host, enum HostRule rule)
{
  bool changed = host->rule != rule;
  if (rule == HOST_PREFERRED) {            // only one host can be preferred
    for (uint8_t i = 0; i < hostCount; i++)
      if (hosts[i].rule == HOST_PREFERRED) hosts[i].rule = HOST_ALLOWED;
  }
  host->rule = rule;

  bool connected = (connection.state == BT_PAIRED_HOST) && sameAddress(&connection.address, &host->address);
  if (rule == HOST_PREFERRED) {
    pairingMode = false;
    startWaiting(millis());
    if (connection.state == BT_PAIRED_HOST) accepted = connected;    // another host makes room for the preferred one
  } else if (!preferredHost()) waitForPreferred = false;
  return !changed || saveHosts();
}

static void activate(struct Host *host)
{
  if (!host) console.println("E: not found");
  else if (host->rule == HOST_BLOCKED) console.println("E: blocked");
  else console.println(setRule(host, HOST_PREFERRED) ? "OK" : "E: storage full");
}

void activateNextHost()
{
  struct Host *current = ((connection.state == BT_PAIRED_HOST) && !refused) ? findHost(&connection.address) : 0;
  struct Host *last = preferredHost() ? preferredHost() : current;     // it is possible that the preferred host was not reachable
  struct Host *next = 0;
  for (uint8_t i = 1; (i <= hostCount) && !next; i++) {
    struct Host *host = &hosts[((last ? last - hosts : hostCount - 1) + i) % hostCount];
    if ((host != current) && (host->rule != HOST_BLOCKED)) next = host;
  }
  activate(next ? next : current);
}

void activateHost(const char *name)
{
  while (*name == ' ') name++;
  struct HostAddress address;
  struct Host *found = ((strlen(name) == ADDRESS_LEN) && parseAddress(name, &address)) ? findHost(&address) : 0;
  for (uint8_t i = 0; *name && (i < hostCount); i++) {
    const char *hostName = hosts[i].name + strspn(hosts[i].name, " ");
    if ((!found || (found->rule == HOST_BLOCKED)) && !strcmp(hostName, name)) found = &hosts[i];
  }
  activate(found);
}

static void removeHost(struct HostAddress address)
{
  SensorAccess access;                     // the pairing is also stored in the flash memory
  if (((connection.state == BT_PAIRED_HOST) || isTemporaryHost()) && !refused && sameAddress(&connection.address, &address))
    refuseHost("removed while connected", false, millis());
  rememberRefusedHost(&address, millis()); // it will try to return
  addRemovedHost(&address);
  btRemovePairing(&address);
  refreshHosts();
  logPairingEvent("removed, pairings in database:", hostCount);
  copyKeys();                              // a removed pairing must not be restored
  if (!preferredHost()) waitForPreferred = false;
  saveHosts();
}

void pairingCommand(const char *parameter)
{
  static const struct { const char *name; enum HostRule rule; } rules[] =
    { {"allow ", HOST_ALLOWED}, {"prefer ", HOST_PREFERRED}, {"block ", HOST_BLOCKED} };

  while (*parameter == ' ') parameter++;
  if (!*parameter || !strcasecmp(parameter, "list")) {
    refreshHosts();
    reportHosts();
    return;
  }
  if (!strcasecmp(parameter, "pair") || !strcasecmp(parameter, "pair stop")) {
    if (parameter[4]) stopPairingMode(millis());
    else startPairingMode(millis());
    console.println("OK");
    return;
  }

  if (!strcasecmp(parameter, "log")) {
    printLog();
    return;
  }

  struct HostAddress address;
  const char *separator = strchr(parameter, ' ');
  bool valid = separator && parseAddress(separator + 1, &address);
  struct Host *host = valid ? findHost(&address) : 0;
  bool temporary = valid && isTemporaryHost() && sameAddress(&connection.address, &address);
  if (!strncasecmp(parameter, "remove ", 7) && (host || temporary)) {
    removeHost(address);
    console.println("OK");
    return;
  }
  if (!host) {
    console.println("E: not found");
    return;
  }
  for (const auto &r : rules) {
    if (strncasecmp(parameter, r.name, strlen(r.name))) continue;
    console.println(setRule(host, r.rule) ? "OK" : "E: storage full");
    return;
  }
  console.println("E: unknown parameter");
}

#endif
