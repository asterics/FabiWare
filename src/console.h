/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: console.h - connections which send AT commands and receive the answers and reports

  Commands can arrive via USB (serial interface) or from the web GUI which is hosted by the device (see webserver.h). An answer is only sent
  to the connection which has sent the command. All other messages (e.g. of commands which are performed by an input) are sent to all of them.

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _CONSOLE_H_
#define _CONSOLE_H_

#include <Arduino.h>

enum ConsolePort { PORT_USB, PORT_WEB, PORT_COUNT };
#define PORT_MASK(port) (1 << (port))
#define ALL_PORTS       (PORT_MASK(PORT_COUNT) - 1)

/** To be used like Serial (only on core0) */
class Console : public Stream {
public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *data, size_t length) override;
  using Print::write;
  int available() override;     // these functions read from the selected connection, or from USB
  int read() override;
  int peek() override;
  void flush() override;

  /** Selects the connections for the output (bit mask of PORT_MASK)
      @return former selection */
  uint8_t select(uint8_t ports);
  uint8_t selected() { return selectedPorts; }

  /** Connections which can receive further reports without waiting */
  uint8_t readyPorts();

private:
  uint8_t selectedPorts = ALL_PORTS;
};

extern Console console;

/** Performs the commands which were received. To be called periodically. */
void receiveCommands();

#endif
