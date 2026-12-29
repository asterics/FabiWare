/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: aux_serial.h - serial connection to the ESP32 Bluetooth module of the FlipMouse

  Replaces the serial interface of the Arduino core (Serial2), because received data must not get lost while a profile is stored: all interrupts
  are blocked then for much longer than the hardware can store the data. Here, data are transferred by the DMA controller in both directions.
  Therefore, sending does not delay the main loop either, unless the buffer is full.

  To be used only on core0.

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _AUX_SERIAL_H_
#define _AUX_SERIAL_H_

#include <Arduino.h>

#define AUX_BUFFER_BITS 13                       // 8 KB for each direction, that is about 0.7 seconds with 115200 baud
#define AUX_BUFFER_SIZE (1 << AUX_BUFFER_BITS)

class AuxSerial : public Stream {
public:
  /** Can be called again for changing the speed, after sending the remaining data */
  void begin(unsigned long baud);

  int available() override;
  int read() override;
  int peek() override;

  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *data, size_t length) override;     // waits if the buffer is full
  using Print::write;

  /** Waits until everything was sent */
  void flush() override;

  /** true if everything was sent */
  bool idle();

private:
  void send();           // starts the transfer of the next part of the buffer
};

extern AuxSerial Serial_AUX;

#endif
