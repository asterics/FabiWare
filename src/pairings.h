/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: pairings.h - paired Bluetooth devices (hosts): list, remove, prefer, block.
  For the FLipMouse, this is done by its separate Bluetooth module (up to 3 connections, see btmodule.h). Everything below is only valid for FABI.

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

  Only one host can be connected at a time, and the connection is always established by the host. Therefore a host can only be refused
  by closing its connection as soon as it was identified:
  - a blocked host is always refused. Its pairing is kept, because it is needed for identifying the host
  - if there is a preferred host, all other paired hosts are refused for a short time after the start and after the end of a connection
  - a host which was removed by the user is refused, because it still tries to connect with its old key all the time. It can be paired
    again as soon as it has stopped trying, that is after the pairing was removed there, too
  - hosts can also have an old key for other reasons, e.g. if the file system was erased, too. They are not refused, so that they can
    pair again. A host which does not store the new pairing ("bonding") can't be stored here either, but it is listed while it is connected
  - in pairing mode, all known hosts are refused, so that a new one can be paired although the others try to connect all the time

  The Bluetooth library stores its keys in the program memory, therefore they are erased by every firmware update. A copy is kept in the
  file system and restored at the next start. It contains everything that is needed for reconnecting without pairing again: the keys of
  this device, the pairings and the notification settings of the hosts. Changes are copied within 8 seconds, removed pairings immediately.

  This module has no access to the hardware, so that it can be tested on a PC. The functions bt...() are implemented in bluetooth.cpp.
*/
#ifndef _PAIRINGS_H_
#define _PAIRINGS_H_

#include <Arduino.h>

/** Performs "AT BP <parameter>" and prints the answer */
void pairingCommand(const char *parameter);

/** Performs "AT BN" and "AT BA <name or address>", prints the answer: selects the host which receives mouse and keyboard actions, by preferring it.
    FABI:      the current host is disconnected, the selected one has to connect itself. It is not known if it is reachable
    FLipMouse: only hosts which are connected at the moment can be selected, so that the actions are never sent to all others instead */
void activateNextHost();
void activateHost(const char *name);

#ifndef FLIPMOUSE

#define MAX_PAIRINGS             16     // same as NVM_NUM_DEVICE_DB_ENTRIES of the Bluetooth library. If exceeded, it replaces the oldest pairing
#define MAX_REMOVED_HOSTS         8
#define PREFERRED_HOST_TIME   10000     // time in which only the preferred host can connect (in milliseconds)
#define PAIRING_MODE_TIME    120000     // the pairing mode ends after this time or as soon as a host was paired
#define REFUSED_HOST_TIME      5000     // a refused host is refused again if it returns within this time (in milliseconds)
#define UNUSED_CONNECTION_TIME 3000     // in pairing mode, a known host has to start pairing within this time
#define STORE_PAIRING_TIME     1000     // the pairing has to be stored within this time after it was completed
#define OLD_KEY_REPORT_TIME   30000     // time in which a host with an old key is reported (in milliseconds)
#define CHECK_KEYS_INTERVAL     100     // one item is compared with the copy of the keys in this interval (in milliseconds)
#define READ_HOSTNAME_DELAY    3000     // a new connection should not be disturbed by reading the name of the host
#define HOSTNAME_BUFFER          64

/** Address of a host. For paired hosts: identity address, does not change even if the host uses random addresses */
struct HostAddress {
  uint8_t type;
  uint8_t bytes[6];
};

enum ConnectionState {
  BT_DISCONNECTED,
  BT_CONNECTING,      // host is not identified yet
  BT_UNKNOWN_HOST,    // not paired (yet)
  BT_PAIRED_HOST
};

struct HostConnection {
  enum ConnectionState state;
  uint16_t number;                 // different for every connection
  struct HostAddress address;      // BT_PAIRED_HOST: identity address, otherwise the address which is currently used by the host
  bool keyRequested;               // the host uses the key of a former pairing
  bool pairingStarted;             // the host pairs (again)
  bool pairingComplete;            // successfully
  bool pairingStored;              // the pairing was established and stored during this connection
  char name[HOSTNAME_BUFFER];      // empty until it was received, see btReadHostName()
};

/** To be called after initStorage() and before starting Bluetooth: restores the keys after a firmware update */
void restorePairings();

/** To be called after starting Bluetooth */
void initPairings();

/** To be called periodically: refuses connections, stores the names of the hosts */
void updatePairings(uint32_t now);

/** Stores an event for troubleshooting, see AT BP log. Can be called by callbacks.
    @param event  must be a constant text */
void logPairingEvent(const char *event, uint32_t value = 0);

// --- implemented in bluetooth.cpp ---
void btInitPairings();
uint8_t btGetPairings(struct HostAddress *list, uint8_t maximum);   // returns the number of pairings
void btRemovePairing(const struct HostAddress *address);
void btGetConnection(struct HostConnection *connection);
void btDisconnect();
void btReadHostName();

// data which is stored by the Bluetooth library. The numbers are used in the file and must not be changed
#define BT_ITEM_ROOT_KEY       0
#define BT_ITEM_IDENTITY_KEY   1
#define BT_ITEM_PAIRINGS       2                                   // one item for each pairing
#define BT_ITEM_NOTIFICATIONS  (BT_ITEM_PAIRINGS + MAX_PAIRINGS)   // notification settings of the hosts
#define MAX_NOTIFICATION_ITEMS 20                                  // same as NVN_NUM_GATT_SERVER_CCC of the Bluetooth library
#define BT_ITEM_COUNT          (BT_ITEM_NOTIFICATIONS + MAX_NOTIFICATION_ITEMS)
#define BT_ITEM_SIZE         128
uint8_t btGetItem(uint8_t item, uint8_t *data);                    // returns the length, 0 if it does not exist
void btRestoreItem(uint8_t item, const uint8_t *data, uint8_t length);
void btItemsRestored();

#endif
#endif
