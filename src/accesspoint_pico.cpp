/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: accesspoint_pico.cpp - Wi-Fi access point: functions for the Raspberry Pi Pico W / Pico 2 W

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#include "accesspoint.h"
#include <hardware/watchdog.h>

bool apPoweredOn() { return !watchdog_caused_reboot(); }

#ifndef FLIPMOUSE

#include "webserver.h"
#include <WiFi.h>
#include <pico/cyw43_arch.h>
#include <pico/unique_id.h>
#include <lwip/netif.h>
#include <lwip/ip.h>

static bool initialised = false;

/* WiFi.end() and WiFi.disconnect() must not be used: they switch off the whole radio chip, including Bluetooth.
   Therefore the network interface is only created once, afterwards only the access point itself is stopped and started. */

static err_t ignorePacket(struct netif *, struct pbuf *, const ip4_addr_t *) { return ERR_OK; }

static err_t initPortalInterface(struct netif *interface)
{
  interface->name[0] = 'c';
  interface->name[1] = 'p';
  interface->mtu = 1500;
  interface->output = ignorePacket;
  return ERR_OK;
}

/** The network library accepts packets for the address of any interface. Therefore this one, which has no hardware, only adds an address. The
    phones send these packets to us because we are the gateway of the network. */
static void addPortalAddress(IPAddress address)
{
  static struct netif interface;
  ip4_addr_t ip, mask, gateway;
  IP4_ADDR(&ip, address[0], address[1], address[2], address[3]);
  IP4_ADDR(&mask, 255, 255, 255, 255);
  IP4_ADDR(&gateway, 0, 0, 0, 0);
  cyw43_arch_lwip_begin();
  netif_add(&interface, &ip, &mask, &gateway, NULL, initPortalInterface, ip_input);
  netif_set_up(&interface);
  netif_set_link_up(&interface);
  cyw43_arch_lwip_end();
}

/** WiFi.softAP() ignores the maximum number of devices, therefore it is directly set in the radio chip, which refuses all others.
    The chip doesn't report errors, therefore the value is read again. */
static void limitDevices()
{
  uint8_t command[] = {'m', 'a', 'x', 'a', 's', 's', 'o', 'c', 0, ACCESSPOINT_DEVICES, 0, 0, 0};
  cyw43_ioctl(&cyw43_state, CYW43_IOCTL_SET_VAR, sizeof(command), command, CYW43_ITF_STA);
  int devices = 0;
  cyw43_wifi_ap_get_max_stas(&cyw43_state, &devices);
  webLog("maximum number of devices: %d%s", devices, (devices == ACCESSPOINT_DEVICES) ? "" : " (limit not accepted)");
}

/** If the driver has to wait before sending a packet, it resets the signal for received packets, but might only fetch the first one of them.
    The others would remain in the radio chip until another one arrives.
    Therefore they are fetched here. If the signal is active, the driver does it by itself. */
static uint32_t fetchedPackets = 0;
static netif_input_fn processPacket = NULL;

static err_t countPacket(struct pbuf *packet, struct netif *interface)
{
  fetchedPackets++;
  return processPacket(packet, interface);
}

static uint32_t fetchWaitingPackets(void *parameter)
{
  struct netif *interface = (struct netif *)parameter;
  if (cyw43_ll_has_work(&cyw43_state.cyw43_ll)) return 0;
  processPacket = interface->input;
  interface->input = countPacket;
  cyw43_ll_process_packets(&cyw43_state.cyw43_ll);       // returns immediately if the driver has fetched everything
  interface->input = processPacket;
  return 0;
}

extern struct netif *__getCYW43Netif();       // network library

void apUpdate()
{
  struct netif *interface = __getCYW43Netif();
  if (interface) async_context_execute_sync(cyw43_arch_async_context(), fetchWaitingPackets, interface);
}

bool apStart(const char *name, IPAddress address, IPAddress portalAddress)
{
  fetchedPackets = 0;
  if (initialised) {
    cyw43_arch_enable_ap_mode(name, NULL, CYW43_AUTH_OPEN);
    WiFi.noLowPowerMode();       // the line above activates it, WiFi.softAP() deactivates it
    limitDevices();
    return true;
  }
  WiFi.softAPConfig(address, address, IPAddress(255, 255, 255, 0));
  initialised = WiFi.softAP(name);
  if (initialised) {
    addPortalAddress(portalAddress);
    limitDevices();
  }
  return initialised;
}

void apStop()
{
  webLog("%lu waiting packets were fetched", (unsigned long)fetchedPackets);
  cyw43_arch_disable_ap_mode();
}

uint16_t apDeviceNumber()
{
  pico_unique_board_id_t id;
  pico_get_unique_board_id(&id);
  uint16_t number = 0;
  for (uint8_t value : id.id) number = number * 31 + value;
  return number;
}

#endif
