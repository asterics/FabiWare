/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: bluetooth.cpp - using external Bluetooth addon for mouse/keyboard control
  Copyright (c) Benjamin Aigner
  For a description of the supported commands see: commands.h

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html
  
*/

#include "bluetooth.h"
#include "blejoystick.h"
#include "hid_hal.h"
#ifdef FLIPMOUSE
  #include "btmodule.h"
#endif

#ifndef FLIPMOUSE   // necessary for RP Pico boards
  // TBD: find out / prevent this redfinition problem !?
  // see workaround: https://github.com/earlephilhower/arduino-pico/issues/2022

  #define HID_REPORT_TYPE_INPUT HID_REPORT_TYPE_INPUT_bt
  #define HID_REPORT_TYPE_OUTPUT HID_REPORT_TYPE_OUTPUT_bt
  #define HID_REPORT_TYPE_FEATURE HID_REPORT_TYPE_FEATURE_bt
  #define hid_report_type_t hid_report_type_t_bt
  #include <btstack.h>
  #include <btstack_tlv.h>
  #include <ble/le_device_db_tlv.h>
  #undef HID_REPORT_TYPE_INPUT
  #undef HID_REPORT_TYPE_OUTPUT
  #undef HID_REPORT_TYPE_FEATURE
  #undef hid_report_type_t
  #include <PicoBluetoothBLEHID.h>
  #include "pairings.h"

  bool isBluetoothConnected() {
    return(PicoBluetoothBLEHID.connected());
  return(true);
  }

  // --- paired devices, see pairings.h ---
  // The callbacks are called in the background by the Bluetooth library. They only store what has happened,
  // everything else is done in the main loop. All other functions have to lock the library while they use it.

  static struct HostConnection host;
  static hci_con_handle_t hostHandle = HCI_CON_HANDLE_INVALID;

  struct BluetoothAccess {
    BluetoothAccess()  { __lockBluetooth(); }
    ~BluetoothAccess() { __unlockBluetooth(); }
  };

  /** The Bluetooth library can report the identification of the host earlier than the connection, therefore this is called for both */
  static void startConnection(hci_con_handle_t handle, uint8_t addressType, const uint8_t *address)
  {
    if (handle == hostHandle) return;
    hostHandle = handle;
    host.state = BT_CONNECTING;
    host.number++;
    host.address.type = addressType;
    memcpy(host.address.bytes, address, sizeof(host.address.bytes));
    host.keyRequested = host.pairingStarted = host.pairingComplete = host.pairingStored = false;
    host.name[0] = 0;
    logPairingEvent("connected, handle", handle);
  }

  static void connectionCallback(uint8_t packetType, uint16_t, uint8_t *packet, uint16_t)
  {
    if (packetType != HCI_EVENT_PACKET) return;
    bd_addr_t address;
    switch (hci_event_packet_get_type(packet)) {
      case SM_EVENT_IDENTITY_RESOLVING_STARTED:
        sm_event_identity_resolving_started_get_address(packet, address);
        startConnection(sm_event_identity_resolving_started_get_handle(packet), sm_event_identity_resolving_started_get_addr_type(packet), address);
        break;
      case HCI_EVENT_META_GAP:
        if (hci_event_gap_meta_get_subevent_code(packet) != GAP_SUBEVENT_LE_CONNECTION_COMPLETE) break;
        if (gap_subevent_le_connection_complete_get_status(packet) != ERROR_CODE_SUCCESS) break;
        gap_subevent_le_connection_complete_get_peer_address(packet, address);
        startConnection(gap_subevent_le_connection_complete_get_connection_handle(packet), gap_subevent_le_connection_complete_get_peer_address_type(packet), address);
        break;
      case HCI_EVENT_LE_META:
        if (hci_event_le_meta_get_subevent_code(packet) != HCI_SUBEVENT_LE_LONG_TERM_KEY_REQUEST) break;
        if (hci_subevent_le_long_term_key_request_get_connection_handle(packet) != hostHandle) break;
        host.keyRequested = true;
        logPairingEvent("key requested");
        break;
      case SM_EVENT_PAIRING_STARTED:
        if (sm_event_pairing_started_get_handle(packet) != hostHandle) break;
        host.pairingStarted = true;
        logPairingEvent("pairing started");
        break;
      case SM_EVENT_JUST_WORKS_REQUEST:
        if (sm_event_just_works_request_get_handle(packet) == hostHandle) host.pairingStarted = true;
        break;
      case SM_EVENT_PAIRING_COMPLETE:
        if (sm_event_pairing_complete_get_handle(packet) != hostHandle) break;
        host.pairingComplete = sm_event_pairing_complete_get_status(packet) == ERROR_CODE_SUCCESS;
        logPairingEvent("pairing complete, status * 256 + reason", sm_event_pairing_complete_get_status(packet) * 256 + sm_event_pairing_complete_get_reason(packet));
        break;
      case SM_EVENT_REENCRYPTION_COMPLETE:
        logPairingEvent("encrypted with known key, status", sm_event_reencryption_complete_get_status(packet));
        break;
      case HCI_EVENT_DISCONNECTION_COMPLETE:
        if (hci_event_disconnection_complete_get_connection_handle(packet) != hostHandle) break;
        hostHandle = HCI_CON_HANDLE_INVALID;
        host.state = BT_DISCONNECTED;
        logPairingEvent("disconnected, reason", hci_event_disconnection_complete_get_reason(packet));
        break;
      case SM_EVENT_IDENTITY_RESOLVING_FAILED:
        if (sm_event_identity_resolving_failed_get_handle(packet) != hostHandle) break;
        host.state = BT_UNKNOWN_HOST;
        logPairingEvent("unknown host, address type", host.address.type);
        break;
      case SM_EVENT_IDENTITY_RESOLVING_SUCCEEDED:
        if (sm_event_identity_resolving_succeeded_get_handle(packet) != hostHandle) break;
        host.address.type = sm_event_identity_resolving_succeeded_get_identity_addr_type(packet);
        sm_event_identity_resolving_succeeded_get_identity_address(packet, host.address.bytes);
        host.state = BT_PAIRED_HOST;
        logPairingEvent("known host, index", sm_event_identity_resolving_succeeded_get_index(packet));
        break;
      case SM_EVENT_IDENTITY_CREATED:      // new pairing
        if (sm_event_identity_created_get_handle(packet) != hostHandle) break;
        host.address.type = sm_event_identity_created_get_identity_addr_type(packet);
        sm_event_identity_created_get_identity_address(packet, host.address.bytes);
        host.pairingStored = true;
        host.state = BT_PAIRED_HOST;
        logPairingEvent("pairing stored, index", sm_event_identity_created_get_index(packet));
        break;
    }
  }

  /** Receives the name of the host. The first query finds it, but only delivers the first 19 bytes for many phones.
      Therefore it is read again completely by the second query. The name is used when it is complete. */
  static void hostNameCallback(uint8_t packetType, uint16_t, uint8_t *packet, uint16_t)
  {
    static char name[HOSTNAME_BUFFER];
    static uint16_t valueHandle = 0;       // != 0: found by the first query
    if (packetType != HCI_EVENT_PACKET) return;

    switch (hci_event_packet_get_type(packet)) {
      case GATT_EVENT_CHARACTERISTIC_VALUE_QUERY_RESULT: {
        if (gatt_event_characteristic_value_query_result_get_handle(packet) != hostHandle) break;
        uint16_t length = min((uint16_t)(sizeof(name) - 1), gatt_event_characteristic_value_query_result_get_value_length(packet));
        memset(name, 0, sizeof(name));
        memcpy(name, gatt_event_characteristic_value_query_result_get_value(packet), length);
        valueHandle = gatt_event_characteristic_value_query_result_get_value_handle(packet);
        break;
      }
      case GATT_EVENT_LONG_CHARACTERISTIC_VALUE_QUERY_RESULT: {
        if (gatt_event_long_characteristic_value_query_result_get_handle(packet) != hostHandle) break;
        uint16_t offset = gatt_event_long_characteristic_value_query_result_get_value_offset(packet);
        if (offset >= sizeof(name) - 1) break;
        uint16_t length = min((uint16_t)(sizeof(name) - 1 - offset), gatt_event_long_characteristic_value_query_result_get_value_length(packet));
        memcpy(name + offset, gatt_event_long_characteristic_value_query_result_get_value(packet), length);
        break;
      }
      case GATT_EVENT_QUERY_COMPLETE: {
        uint16_t handle = valueHandle;
        valueHandle = 0;
        if (gatt_event_query_complete_get_handle(packet) != hostHandle) break;
        if (handle && (gatt_client_read_long_value_of_characteristic_using_value_handle(hostNameCallback, hostHandle, handle) == ERROR_CODE_SUCCESS)) break;
        memcpy(host.name, name, sizeof(name));
        logPairingEvent("name received, length", strlen(name));
        name[0] = 0;
        break;
      }
    }
  }

  void btInitPairings()
  {
    static btstack_packet_callback_registration_t hciCallback, smCallback;
    BluetoothAccess access;
    hciCallback.callback = connectionCallback;
    hci_add_event_handler(&hciCallback);
    smCallback.callback = connectionCallback;
    sm_add_event_handler(&smCallback);
    // Default of the library: the key of a host is calculated again if its pairing does not exist any more.
    // A removed host could still connect, but it would neither be listed nor receive any reports.
    sm_allow_ltk_reconstruction_without_le_device_db_entry(0);
    gatt_client_init();
    gatt_client_mtu_enable_auto_negotiation(0);
  }

  uint8_t btGetPairings(struct HostAddress *list, uint8_t maximum)
  {
    BluetoothAccess access;
    uint8_t count = 0;
    for (int i = 0; (i < le_device_db_max_count()) && (count < maximum); i++) {
      int type = BD_ADDR_TYPE_UNKNOWN;
      le_device_db_info(i, &type, list[count].bytes, NULL);
      if (type == BD_ADDR_TYPE_UNKNOWN) continue;
      list[count++].type = type;
    }
    return count;
  }

  void btRemovePairing(const struct HostAddress *address)
  {
    BluetoothAccess access;
    bd_addr_t bytes;
    memcpy(bytes, address->bytes, sizeof(bytes));
    gap_delete_bonding((bd_addr_type_t)address->type, bytes);
  }

  void btGetConnection(struct HostConnection *connection)
  {
    BluetoothAccess access;
    *connection = host;
  }

  static constexpr uint32_t makeTag(char a, char b, char c, uint8_t d)
  {
    return ((uint32_t)a << 24) | ((uint32_t)b << 16) | ((uint32_t)c << 8) | d;
  }

  /** Names of the items in the storage of the Bluetooth library, see sm.c, le_device_db_tlv.c and att_server.c of BTstack */
  static uint32_t itemTag(uint8_t item)
  {
    if (item == BT_ITEM_ROOT_KEY)     return makeTag('S', 'M', 'E', 'R');
    if (item == BT_ITEM_IDENTITY_KEY) return makeTag('S', 'M', 'I', 'R');
    if (item < BT_ITEM_NOTIFICATIONS) return makeTag('B', 'T', 'D', item - BT_ITEM_PAIRINGS);
    return makeTag('B', 'T', 'C', item - BT_ITEM_NOTIFICATIONS);
  }

  uint8_t btGetItem(uint8_t item, uint8_t *data)
  {
    BluetoothAccess access;
    const btstack_tlv_t *storage = NULL;
    void *context;
    btstack_tlv_get_instance(&storage, &context);
    if (!storage) return 0;
    int length = storage->get_tag(context, itemTag(item), NULL, 0);
    if ((length <= 0) || (length > BT_ITEM_SIZE)) return 0;
    return storage->get_tag(context, itemTag(item), data, length);
  }

  void btRestoreItem(uint8_t item, const uint8_t *data, uint8_t length)
  {
    BluetoothAccess access;
    const btstack_tlv_t *storage = NULL;
    void *context;
    btstack_tlv_get_instance(&storage, &context);
    if (storage) storage->store_tag(context, itemTag(item), data, length);
  }

  void btItemsRestored()
  {
    BluetoothAccess access;
    const btstack_tlv_t *storage = NULL;
    void *context;
    btstack_tlv_get_instance(&storage, &context);
    if (storage) le_device_db_tlv_configure(storage, context);   // reads the list of pairings again
  }

  void btDisconnect()
  {
    BluetoothAccess access;
    if (hostHandle != HCI_CON_HANDLE_INVALID) gap_disconnect(hostHandle);
  }

  void btReadHostName()
  {
    BluetoothAccess access;
    if (hostHandle != HCI_CON_HANDLE_INVALID)
      gatt_client_read_value_of_characteristics_by_uuid16(hostNameCallback, hostHandle, 0x0001, 0xffff, ORG_BLUETOOTH_CHARACTERISTIC_GAP_DEVICE_NAME);
  }

  // --- joystick, see blejoystick.h ---
  // The library JoystickBLE is not used: if it is part of the firmware, the joystick can't be switched off any more,
  // and it does not free the memory of its reports.

  #define KEYBOARD_MOUSE_REPORTS  4      // kinds of reports, like in the library: keyboard, consumer keys, mouse, 1 more
  #define JOYSTICK_REPORT_ID      4      // fixed in the description of the services, see PicoBluetoothBLEHID.h

  static void connectionIncludesJoystick() {}

  class BleJoystick : public HID_Joystick {
    void send_now() override {
      static uint8_t report[sizeof(data) + 1];       // is used until it was sent
      if (!bleJoystickEnabled()) return;
      report[0] = JOYSTICK_REPORT_ID;
      memcpy(report + 1, &data, sizeof(data));
      PicoBluetoothBLEHID.send(report, sizeof(report));
    }
  };
  static BleJoystick bleJoystick;

  void joystickBTAxis(int axis, int value) { setJoystickAxis(bleJoystick, axis, value); }
  void joystickBTButton(uint8_t nr, int val) { bleJoystick.button(nr, val); }
  void joystickBTHat(int val) { bleJoystick.hat(val); }

  static uint8_t *hidDescription = NULL;             // tells the host which kinds of reports are sent
  static uint16_t hidDescriptionSize = 0;

  static void createHidDescription()
  {
    __SetupHIDreportmap(__BLEInstallMouse, __BLEInstallKeyboard, bleJoystickEnabled() ? connectionIncludesJoystick : NULL, false, &hidDescriptionSize, &hidDescription);
  }

  /** Replaces the description which was used for starting Bluetooth */
  static void useHidDescription()
  {
    static hids_device_report_t reports[KEYBOARD_MOUSE_REPORTS + 1];
    hids_device_init_with_storage(0, hidDescription, hidDescriptionSize, KEYBOARD_MOUSE_REPORTS + (bleJoystickEnabled() ? 1 : 0), reports);
  }

  void startBluetooth(const char *name)
  {
    createHidDescription();
    PicoBluetoothBLEHID.startHID(name, name, __BLEGetAppearance(), hidDescription, hidDescriptionSize);
    {
      BluetoothAccess access;
      useHidDescription();
    }
    MouseBLE.begin(name);          // Bluetooth is already running: they only prepare themselves
    KeyboardBLE.begin(name);
  }

  void stopBluetooth()
  {
    MouseBLE.end();
    KeyboardBLE.end();
  }

  void changeBleJoystick(bool enabled)
  {
    if (enabled != bleJoystickEnabled()) {
      if (!storeBleJoystick(enabled)) {
        console.println("E: storage full");
        return;
      }
      uint8_t *former = hidDescription;
      createHidDescription();
      {
        BluetoothAccess access;
        useHidDescription();
        if (hostHandle != HCI_CON_HANDLE_INVALID) gap_disconnect(hostHandle);
      }
      free(former);
      for (uint8_t i = 0; (i < 50) && isBluetoothConnected(); i++) delay(10);      // no reports until it is closed
    }
    console.println("OK");
  }

  bool bleJoystickApplied() { return true; }

#else      // from here, the code is only relevant for the FlipMouse with Arduino Nano 2040 Connect + ESP32 (using our BLE Hid implementation)

  //necessary to include keyboard / keyboardlayout.h to have access to the key definitions
  #include <Keyboard.h>
  #include <KeyboardLayout.h>
  //we fetch the keyboard layout map via keys.h
  #include "keys.h"
  
  #define BT_MINIMUM_SENDINTERVAL 20     // reduce mouse reports in BT mode (in milliseconds) !
  
  
  uint8_t bt_available = 0;
  uint8_t activeKeyCodes[6];
  uint8_t activeModifierKeys = 0;
  uint8_t activeMouseButtons = 0;
  
  //directly work in this report as it is easy & better to handle
  int8_t joystickReport[11] = {0};
  
  long btsendTimestamp = millis();
  unsigned long upgradeTimestamp = 0;          // eventually come back to AT mode from an unsuccessful BT module upgrade !
  uint8_t readstate_f=0;              // needed to track the return value status during addon upgrade mode
  
  /**
     @name mouseBT
     @param x relative movement x axis
     @param y relative movement y axis
     @param scroll relative scroll actions
     @return
  
     this method sends a mouse command via the Bluetooth module.
     Mouse movements, buttons and scroll wheel.
     The limit for the movement is +127/-127
  */
  void mouseBT(int x, int y, uint8_t scroll)
  {
    static int oldMouseButtons = 0;
    static int accuX = 0, accuY = 0;
  
  #ifdef DEBUG_OUTPUT_FULL
    DEBUG_OUT.println("BT mouse actions:");
    DEBUG_OUT.print("buttons: 0x");
    DEBUG_OUT.println(activeMouseButtons, HEX);
    DEBUG_OUT.print("x/y/scroll: ");
    DEBUG_OUT.print(x, DEC);
    DEBUG_OUT.print("/");
    DEBUG_OUT.print(y, DEC);
    DEBUG_OUT.print("/");
    DEBUG_OUT.println(scroll, DEC);
  #endif
  
    accuX += x;
    accuY += y;
  
    if ((activeMouseButtons != oldMouseButtons) ||
        ((uint32_t)abs((long int)(millis()-btsendTimestamp)) > BT_MINIMUM_SENDINTERVAL ))
    {
      btsendTimestamp = millis();
  
      ///@todo refactor this code here, send more efficient mouse report data.
      //starting RAW HID mouse report
      //according to:
      //https://learn.adafruit.com/introducing-bluefruit-ez-key-diy-bluetooth-hid-keyboard/sending-keys-via-serial
  
      beginBTModuleMessage();
      Serial_AUX.write((uint8_t)0xFD);
  
      //stuffing...
      Serial_AUX.write((uint8_t)0x00);
      Serial_AUX.write((uint8_t)0x03);
  
      //masked buttons:
      //left: (1<<0)
      //right: (1<<1)
      //middle: (1<<2) (not sure)
      Serial_AUX.write(activeMouseButtons);
  
      //send x/y relative movement
      Serial_AUX.write((uint8_t)accuX);
      Serial_AUX.write((uint8_t)accuY);
  
      //wheel. Unsupported by EZKey, but implement in our ESP32 module
      Serial_AUX.write((uint8_t)scroll);
      //some additional bytes...
      Serial_AUX.write((uint8_t)0x00);
      Serial_AUX.write((uint8_t)0x00);
  
      accuX = 0; accuY = 0;
      oldMouseButtons = activeMouseButtons;
    }
  }
  
  /**
     @name mouseBTPress
     @param mousebutton uint8_t contains all buttons to be pressed (masked): (1<<0) left; (1<<1) right; (1<<2) middle
     @return none
  */
  void mouseBTPress(uint8_t mousebutton)
  {
    activeMouseButtons |= mousebutton;
    //update buttons without sending relative data for x/y/wheel
    mouseBT(0, 0, 0);
  }
  
  /**
     @name mouseBTRelease
     @param mousebutton uint8_t contains all buttons to be release (masked): (1<<0) left; (1<<1) right; (1<<2) middle
     @return none
  */
  void mouseBTRelease(uint8_t mousebutton)
  {
    activeMouseButtons &= ~mousebutton;
    //update buttons without sending relative data for x/y/wheel
    mouseBT(0, 0, 0);
  }
  
  /**
     @name isMouseBTPressed
     @param mousebutton buttons which should be polled
     @return boolan
  */
  boolean isMouseBTPressed(uint8_t mousebutton)
  {
    if (activeMouseButtons & mousebutton) return true;
    return false;
  }
  
  
  /**
     @name sendBTKeyboardReport
     @param none
     @return none
  
     Sends a full keyboard report where all keys contained in activeKeyCodes
     and activeModifierKeys will be sent
  
     @todo Should we send with a different API here when upgrading to ESP32miniBT v0.2?
  */
  void sendBTKeyboardReport()
  {
  #ifdef DEBUG_OUTPUT_FULL
    DEBUG_OUT.println("BT keyboard actions:");
    DEBUG_OUT.print("modifier: 0x");
    DEBUG_OUT.println(activeModifierKeys, HEX);
    DEBUG_OUT.println("activeKeyCodes: ");
    DEBUG_OUT.println(activeKeyCodes[0], HEX);
    DEBUG_OUT.println(activeKeyCodes[1], HEX);
    DEBUG_OUT.println(activeKeyCodes[2], HEX);
    DEBUG_OUT.println(activeKeyCodes[3], HEX);
    DEBUG_OUT.println(activeKeyCodes[4], HEX);
    DEBUG_OUT.println(activeKeyCodes[5], HEX);
  #endif
  
    beginBTModuleMessage();
    Serial_AUX.write((uint8_t)0xFD);            //raw HID
    Serial_AUX.write((uint8_t)activeModifierKeys);    //modifier keys
    Serial_AUX.write((uint8_t)0x00);
    Serial_AUX.write((uint8_t)activeKeyCodes[0]); //key 1
    Serial_AUX.write((uint8_t)activeKeyCodes[1]);     //key 2
    Serial_AUX.write((uint8_t)activeKeyCodes[2]);     //key 3
    Serial_AUX.write((uint8_t)activeKeyCodes[3]);     //key 4
    Serial_AUX.write((uint8_t)activeKeyCodes[4]);     //key 5
    Serial_AUX.write((uint8_t)activeKeyCodes[5]);     //key 6
  }
  
  /**
     @name keyboardBTPress
     @param int k Key to be pressed
     @return none
  
     Press a key, value is the same as in Keyboard.press().
     Because the Keyboard library does not export the raw keycodes or
     the full report, we copy the code of the Keyboard library to here.
  */
  void keyboardBTPress(int k)
  {
    uint8_t currentIndex = 0;
    const uint8_t *_asciimap = getKeyboardLayout();
    if(_asciimap == 0) return; //invalid layout pointer.
    
    if (k >= 136) {     // it's a non-printing key (not a modifier)
      k = k - 136;
    } else if (k >= 128) {  // it's a modifier key
      activeModifierKeys |= (1<<(k-128));
      k = 0;
    } else {        // it's a printing key
      k = pgm_read_byte(_asciimap + k);
      if (!k) {
        return;
      }
      if ((k & ALT_GR) == ALT_GR) {
        activeModifierKeys |= 0x40;   // AltGr = right Alt
        k &= 0x3F;
      } else if ((k & SHIFT) == SHIFT) {
        activeModifierKeys |= 0x02; // the left shift modifier
        k &= 0x7F;
      }
      if (k == ISO_REPLACEMENT) {
        k = ISO_KEY;
      }
    }
  
    // check the active key codes for a free slot or overwrite the last one
    while ((activeKeyCodes[currentIndex] != 0) && (activeKeyCodes[currentIndex] != k) && (currentIndex < 6))
      currentIndex++;
    //set the key code to the array
    activeKeyCodes[currentIndex] = k;
    //send the new keyboard report
    sendBTKeyboardReport();
  }
  
  /**
     @name keyboardBTRelease
     @param int k Key to be released
     @return none
  
     Release a key, value is the same as in Keyboard.release().
     Because the Keyboard library does not export the raw keycodes or
     the full report, we copy the code of the Keyboard library to here.
  */
  void keyboardBTRelease(int k)
  {
    uint8_t currentIndex = 0;
    const uint8_t *_asciimap = getKeyboardLayout();
    if(_asciimap == 0) return; //invalid layout pointer.
    
    if (k >= 136) {     // it's a non-printing key (not a modifier)
      k = k - 136;
    } else if (k >= 128) {  // it's a modifier key
      activeModifierKeys &= ~(1<<(k-128));
      k = 0;
    } else {        // it's a printing key
      k = pgm_read_byte(_asciimap + k);
      if (!k) {
        return;
      }
      if ((k & ALT_GR) == ALT_GR) {
        activeModifierKeys &= ~(0x40);   // AltGr = right Alt
        k &= 0x3F;
      } else if ((k & SHIFT) == SHIFT) {
        activeModifierKeys &= ~(0x02);  // the left shift modifier
        k &= 0x7F;
      }
      if (k == ISO_REPLACEMENT) {
        k = ISO_KEY;
      }
    }
    //check the active key codes for the pressed key
    while ((activeKeyCodes[currentIndex] != k) && (currentIndex < 6)) currentIndex++;
    //delete the key code from the array
    for (int i = currentIndex; i < 5; i++)
      activeKeyCodes[i] = activeKeyCodes[i + 1];
    activeKeyCodes[5] = 0;
  
    //send the new keyboard report
    sendBTKeyboardReport();
  }
  
  /**
     @name keyboardBTReleaseAll
     @param none
     @return none
  
     Release all previous pressed keyboard keys
  */
  void keyboardBTReleaseAll()
  {
    //reset all activeKeyCodes to 0x00
    for (uint8_t i = 0; i <= 5; i++) activeKeyCodes[i] = 0;
    //reset all modifier keys
    activeModifierKeys = 0;
    //send a keyboard report (now empty)
    sendBTKeyboardReport();
  }
  
  
  /**
     @name keyboardBTPrint
     @param char* writeString string to typed by the Bluetooth HID keyboard
     @return none
  
     This method prints out an ASCII string via the
     Bluetooth module
  */
  void keyboardBTPrint(char * writeString)
  {
    uint16_t i = 0;
  
    // print each char of the string
    while (writeString[i])
    {
      keyboardBTPress(writeString[i]);
      delay(10);
      keyboardBTRelease(writeString[i]);
      delay(10);
      i++;
    }
  }
  
  /**
     @name initBluetooth
     @param none
     @return none
  
     Initialize the Bluetooth module on the external serial port.
     If the module returns a valid version string, BT communication is
     enabled (bt_enable is set to 1).
  
     @see bt_enable
  
  */
  void initBluetooth()
  {
  #ifdef DEBUG_OUTPUT_FULL
    DEBUG_OUT.println("init Bluetooth");
  #endif
    //start the AUX serial port 115200 8N1
    ///@note FM2 uses 9k6, ESP32 firmware must detect board and baud rate setting
    Serial_AUX.begin(115200);

    resetBTModule(0);  // start ESP32 module!
    delay (500);
    Serial_AUX.flush();
    
    bt_available = 1;
  }
  
  /**
     @name setBTName
     @param char * BTName: module name for BT-advertising
     @return none
  
     sets the BT module name for advertising/pairing.
  
  */
  void setBTName(char * BTName) {
    //set module name for BT advertising
    beginBTModuleMessage();
    Serial_AUX.print("$NAME ");
    Serial_AUX.println(BTName);  
  }
  
  /**
     @name unpairAllBT
     @return none
  
     forget all paired devices
  
  */
  void unpairAllBT() {
    beginBTModuleMessage();
    Serial_AUX.println("$DP");
  }
  
  
  /**
     @name isBluetoothAvailable
     @param none
     @return true, if the BT module is available, false if not
  
     This method returns true, if the BT module is available and delivered
     a valid version string
     False will be returned otherwise
  */
  bool isBluetoothAvailable()
  {
    return bt_available;
  }
  
  /**
     @name startBTPairing
     @param none
     @return none
     @note Not implemented
  */
  bool startBTPairing()
  {
    //we will send a command to the BT addon board here.
    ///@todo which command & implement on BT addon
    return true;
  }
  
  
  /**
     @name performAddonUpgrade
     @param none
     @return none
  
     handle states and data transfer for BT-Addon firmware update
  */
  void performAddonUpgrade() 
  {
    if (addonUpgrade == BTMODULE_UPGRADE_BOOTLOADER) {
      if (passThroughBTModule()) return;
      addonUpgrade = BTMODULE_UPGRADE_IDLE;
      resetBTModule(0);     // start the program of the module
      return;
    }

    //update start
    if(addonUpgrade == BTMODULE_UPGRADE_START)
    {
      Serial_AUX.begin(500000); //switch to higher speed...
      Serial.flush();
      Serial_AUX.flush();
      //remove everything from buffers...
      while(Serial.available()) Serial.read();
      while(Serial_AUX.available()) Serial_AUX.read();
      addonUpgrade = BTMODULE_UPGRADE_RUNNING;
      upgradeTimestamp=millis();
      return;
    }
  
    if(addonUpgrade == BTMODULE_UPGRADE_RUNNING)
    {
      if(Serial.available()) upgradeTimestamp=millis();   // incoming data: assume working upgrade!
      else {
        // 20 seconds no data -> return to AT mode !
        if((uint32_t)abs((long int)(millis()-upgradeTimestamp)) > 20000) {
          addonUpgrade = BTMODULE_UPGRADE_IDLE;
          Serial_AUX.begin(115200); //switch to lower speed...   // NOTE: changed for RP2040! 
          Serial.flush();
          Serial_AUX.flush();
          restartedBTModule();
          return;
        }
      }
          
      while(Serial.available()) Serial_AUX.write(Serial.read());
      while(Serial_AUX.available()) {
        int inByte = Serial_AUX.read();
        Serial.write(inByte);
        switch (readstate_f) {
          case 0:
              if (inByte=='$') readstate_f++;
             break;
          case 1:
              if (inByte=='F') readstate_f++; else readstate_f=0;
            break;
          case 2:
              if (inByte=='I') readstate_f++; else readstate_f=0;
            break;
          case 3:
              if (inByte=='N') {
              addonUpgrade = BTMODULE_UPGRADE_IDLE;
              bt_available = 1;
              readstate_f=0;
              delay(50);
              Serial_AUX.begin(115200); //switch to lower speed...  // NOTE: changed for RP2040! 
              Serial.flush();
              Serial_AUX.flush();
              restartedBTModule();
              } else readstate_f=0;
            break;
          default: 
          readstate_f=0;
        }
      }
      return;
    }
  }
  
  
  // NOTE: changed for RP2040! 
  /**
     @name resetBTModule
     @param downloadMode if true, ESP32 is put in FW download mode
     @return none
  
     resets the ESP32 connected to the RP2020 on the ArduinoNanoConnect board
  */
  void resetBTModule (int downloadMode)
  {
    pinMode (6,OUTPUT); digitalWrite (6, HIGH);  // orange led  on ArduinoNano2040Connect
  
    if (downloadMode) {
       Serial.println ("ESP32 put into download mode!");    
       pinMode (2,OUTPUT); digitalWrite (2, LOW);   // ESP32 GPIO0 pin on ArduinoNano2040Connect
       delay(100);
       pinMode (3,OUTPUT); digitalWrite (3, LOW);   // ESP32 reset pin on ArduinoNano2040Connect
       delay(100);
       digitalWrite (3, HIGH);  // release reset
       delay(1000);
       digitalWrite (2, HIGH);  // release GPIO0
    } else {
      Serial.println ("ESP32 reset!"); 
      restartBTModule();
    }
   
    digitalWrite (6, LOW);
    restartedBTModule();
  }

  void restartBTModule()
  {
    pinMode (3,OUTPUT);
    digitalWrite (3, LOW);   // ESP32 reset pin on ArduinoNano2040Connect
    delay(100);
    digitalWrite (3, HIGH);  // release reset
    restartedBTModule();
  }
  
  
  /**
     @name sendBTJoystickReport
     @param none
     @return none
  
     Sends the joystick report
  */
  void sendBTJoystickReport()
  {
    beginBTModuleMessage();
    Serial_AUX.write((uint8_t)0xFD); //raw HID report
    Serial_AUX.write((uint8_t)0x00); //stuffing
    Serial_AUX.write((uint8_t)0x01); //joystick interface
    for(uint8_t i = 0; i<11; i++) Serial_AUX.write(joystickReport[i]);
  }
  
    /**
     @name joystickBTAxis
     @param int axis       select axis (0-5): X, Y, Z, Rx, Ry, Rz
     @param int value      new value for axis, 0-1023
     @return none
 
     Updates axis on the Joystick report for the BT firmware. Updated report is sent.
     @note Parameter range for axis is 0-1023, but we only have int8_t ranges, so it is mapped.
  */
  void joystickBTAxis(int axis, int value)
  {
    if (axis < 0 || axis > 5) return;  // if invalid axis, do nothing

    // map the axis to int8
    int8_t mapped_value = map(constrain(value, 0, 1023), 0, 1023, -127, 127);
        
    // update the report bytes, which are in the order X, Y, Z, Rz, Rx, Ry
    static const uint8_t position[] = {0, 1, 2, 4, 5, 3};
    joystickReport[position[axis]] = mapped_value;

    // send the updated report
    sendBTJoystickReport();
  }
  
  
  /**
     @name joystickBTButton
     @param uint8_t nr    button number (1-32)
     @param int     val   state for button, 0 released; != 0 pressed
  
     Update button field of the BT joystick report & sends it.
  */
  void joystickBTButton(uint8_t nr, int val)
  {
    int8_t *out = 0; // get a pointer to the right byte for the button
    uint8_t shift;   // determine the individual bit in this byte
    if(nr >= 1 && nr <=8) { out = &joystickReport[7]; shift = nr - 1 ; }
    if(nr >= 9 && nr <=16) { out = &joystickReport[8]; shift = nr - 9; }
    if(nr >= 17 && nr <=24) { out = &joystickReport[9]; shift = nr - 17; }
    if(nr >= 25 && nr <=32) { out = &joystickReport[10]; shift = nr - 25; }
    
    if(out)
    {
      if(val) *out |= (1<<shift);
      else *out &= ~(1<<shift);
    }
    
    sendBTJoystickReport();
  }
  
  
  /**
     @name joystickBtHat
     @param int     val   Hat position, 0-360 or -1
  
     Update BT joystick hat: 0-360 for position (mapped to 8 positions); -1 is rest position
     The updated report is sent.
  */
  void joystickBTHat(int val)
  {
    if(val < 0) joystickReport[6] = 0;
    if(val >= 0 && val <= 360) joystickReport[6] = (val % 360) / 45 + 1;  // 1: up, 2: up-right, ... 8: up-left
    
    sendBTJoystickReport();
  }
  
#endif
