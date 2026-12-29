/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: accesspoint.h - Wi-Fi access point for configuring the device without USB connection

  The device creates its own Wi-Fi network and hosts the web GUI, e.g. for tablets which can't use the GUI via USB. Phones and computers open
  the web GUI automatically after connecting to this network ("captive portal", see webserver.h and dns.h).
  For the FlipMouse, this is done by its Bluetooth module, only the first group of functions is available there (see btmodule.h).

  The access point is only active on request: if button 1 is pressed while the device is switched on, or by AT WF, which can also be used as
  action of an input. It is switched off again if no web GUI has been connected for some time. Bluetooth remains active.

  The network has no password, so that it is easy to use: while it is active, everybody nearby can change the settings. But it only accepts one
  phone or computer at the same time, others are refused until this one leaves the network.

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _ACCESSPOINT_H_
#define _ACCESSPOINT_H_

#include <Arduino.h>

#define ACCESSPOINT_DEVICES  1                    // several users must not change the settings at the same time
#define ACCESSPOINT_TIMEOUT  (10 * 60 * 1000UL)   // time without connected web GUI until the access point is switched off
// Two addresses are necessary for opening the web GUI automatically:
// - the web GUI has a private address, because browsers warn about unencrypted pages with a public address
// - all names lead to a public address, because newer versions of Android ignore the answers of private ones. From there, the web server
//   redirects to the web GUI.
#define ACCESSPOINT_ADDRESS  10, 1, 1, 1
#define PORTAL_ADDRESS       4, 3, 2, 1

/** To be called at startup when the buttons are available: the access point is started if button 1 is pressed */
void checkAccessPointButton();

/** Performs the parameter of AT WF, see commands.h */
void performAccessPointCommand(const char *parameter);

/** To be called periodically */
void updateAccessPoint(uint32_t now);

bool accessPointActive();
void stopAccessPoint();


// functions which depend on the hardware, see accesspoint_pico.cpp
bool apStart(const char *name, IPAddress address, IPAddress portalAddress);
void apUpdate();                 // to be called periodically while the access point is active
void apStop();
bool apPoweredOn();              // false if the program was restarted by itself, e.g. for waking up from sleep mode by pressing a button
uint16_t apDeviceNumber();       // different for each device, does not change
#endif
