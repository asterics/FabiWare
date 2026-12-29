/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: dns.h - name server of the Wi-Fi access point

  Every name leads to this device. So the requests which phones and computers send for checking the internet access arrive at our web server,
  which answers with the address of the web GUI ("captive portal", see webserver.h).

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _DNS_H_
#define _DNS_H_

#include <Arduino.h>

void startDns(IPAddress address);
void stopDns();

/** To be called periodically */
void updateDns();

/** Changes a request to its answer.
    @param size  of the buffer
    @return length of the answer, 0 if the request is not valid */
uint16_t createDnsAnswer(uint8_t *data, uint16_t length, uint16_t size, const uint8_t address[4]);

#endif
