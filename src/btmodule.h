/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: btmodule.h - exchanges messages with the ESP32 Bluetooth module of the FlipMouse

  The ESP32 (firmware: https://github.com/asterics/esp32_mouse_keyboard) is responsible for Bluetooth, the paired devices, the Wi-Fi access point
  and the web server. This module
  - forwards AT BP and AT WF to it and its answers to the connection which has sent the command
  - receives the AT commands of the web GUI which is connected via Wi-Fi, and sends the answers and reports
  - knows if Bluetooth and Wi-Fi are active, for tones, LEDs and display
  Therefore it implements pairingCommand() and the functions of accesspoint.h and webserver.h which are used by other modules.

  Messages of the ESP32 are complete lines. Unknown lines and answers to AT BC are forwarded to USB.
  Paired devices and Wi-Fi need version 0.5.0 of its firmware, everything else also works with older versions.

  This module has no access to the hardware, so that it can be tested on a PC.

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _BTMODULE_H_
#define _BTMODULE_H_

#include <Arduino.h>

/** To be called periodically: processes the messages of the module */
void updateBTModule();

/** To be called after a reset or a firmware update of the module */
void restartedBTModule();

/**
   Connects USB directly with the module, so that a program on the PC can use the boot loader in the ESP32 chip (web GUI or esptool).
   This boot loader is always available, even if the firmware of the module or its updater (AT UG) does not work any more.
*/
void startBTModulePassThrough();

/**
   To be called periodically instead of updateBTModule()
   @return false at the end: the program on the PC has closed the connection, or there were no data for a long time
*/
bool passThroughBTModule();

/** To be called before other data are sent to the module: they must not be inserted into a line for the web GUI */
void beginBTModuleMessage();

/** true if the version of the module is known, or if it does not answer */
bool btModuleReady();

/** true if the firmware of the module supports paired devices (AT BP) and Wi-Fi (AT WF) */
bool btModuleHasWifi();

#endif
