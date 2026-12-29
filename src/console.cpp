/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: console.cpp - connections which send AT commands and receive the answers and reports

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#include "parser.h"
#include "reporting.h"
#ifndef FLIPMOUSE
  #include "webserver.h"
#endif

Console console;

size_t Console::write(const uint8_t *data, size_t length)
{
  #ifndef FLIPMOUSE
    if (selectedPorts & PORT_MASK(PORT_WEB)) webWrite(data, length);
  #endif
  if (selectedPorts & PORT_MASK(PORT_USB)) return Serial.write(data, length);
  return length;
}

int Console::available()
{
  #ifndef FLIPMOUSE
    if (selectedPorts == PORT_MASK(PORT_WEB)) return webAvailable();
  #endif
  return Serial.available();
}

int Console::read()
{
  #ifndef FLIPMOUSE
    if (selectedPorts == PORT_MASK(PORT_WEB)) return webRead();
  #endif
  return Serial.read();
}

int Console::peek()
{
  #ifndef FLIPMOUSE
    if (selectedPorts == PORT_MASK(PORT_WEB)) return webPeek();
  #endif
  return Serial.peek();
}

void Console::flush()
{
  if (selectedPorts & PORT_MASK(PORT_USB)) Serial.flush();
}

uint8_t Console::select(uint8_t ports)
{
  uint8_t former = selectedPorts;
  selectedPorts = ports;
  return former;
}

uint8_t Console::readyPorts()
{
  uint8_t ports = PORT_MASK(PORT_USB);
  #ifndef FLIPMOUSE
    if (webReadyForReport()) ports |= PORT_MASK(PORT_WEB);
  #endif
  return ports;
}

static void receiveFrom(enum ConsolePort port)
{
  uint8_t former = console.select(PORT_MASK(port));
  while (console.available() > 0) parseByte(port, console.read());
  console.select(former);
}

void receiveCommands()
{
  receiveFrom(PORT_USB);
  #ifndef FLIPMOUSE
    updateWebServer();
    if (!webConnected()) {      // reports and incomplete commands are not meant for the next connection
      reportPorts &= ~PORT_MASK(PORT_WEB);
      resetParser(PORT_WEB);
    }
    receiveFrom(PORT_WEB);
  #endif
}
