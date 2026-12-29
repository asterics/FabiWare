/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: webserver.h - hosts the web GUI and exchanges AT commands with it

  Small web server for one user. For the FlipMouse, this is done by its Bluetooth module: only the last group of functions is available there, for
  exchanging AT commands with the web GUI (see btmodule.h).
  - the web GUI is part of the firmware, as a single compressed page (see scripts/pack_webgui.py)
  - requests for any other server are redirected to this page. Together with dns.h, this is a "captive portal": phones and computers open
    the web GUI automatically after connecting to the network.
  - AT commands, answers and reports are exchanged via a WebSocket connection (address /ws), as the same text as via USB.
    There is only one such connection: a new one replaces the former one, which can be left over e.g. from a tablet in standby.

  Nothing in this module waits for the network, because it runs in the main loop together with mouse and keyboard. The only exception are
  answers which exceed the buffer, see webWrite().

  Web pages of other servers can't use the connection: address and origin of the page are checked.

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _WEBSERVER_H_
#define _WEBSERVER_H_

#include <Arduino.h>

/** @param address  of this device as used by the browser, e.g. "10.1.1.1" */
void startWebServer(uint16_t port, const char *address);
void stopWebServer();

/** To be called periodically */
void updateWebServer();

/** Log of the last requests, for troubleshooting */
void webLog(const char *format, ...);
void printWebLog(Stream *S);

/** true if a web GUI is connected */
bool webConnected();

/** Received AT commands, like the functions of Serial */
int webAvailable();
int webRead();
int webPeek();

/** Sends a text to the web GUI if it is connected. Waits only if the buffer is full; the connection is closed if this takes too long. */
void webWrite(const uint8_t *data, size_t length);

/** false if former data were not sent yet: reports are skipped then */
bool webReadyForReport();

#endif
