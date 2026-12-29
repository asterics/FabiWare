/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: aux_serial.cpp - serial connection to the ESP32 Bluetooth module of the FlipMouse

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#ifdef FLIPMOUSE

#include "aux_serial.h"
#include <hardware/dma.h>
#include <hardware/gpio.h>
#include <hardware/uart.h>

#define AUX_UART   uart1
#define AUX_TX_PIN 8
#define AUX_RX_PIN 9
#define ENDLESS    0xFFFFFFFF       // number of transfers: enough for several days without interruption

AuxSerial Serial_AUX;

// ring buffers. For receiving, the address must be aligned because the DMA controller returns to the start by itself
static uint8_t rxBuffer[AUX_BUFFER_SIZE] __attribute__((aligned(AUX_BUFFER_SIZE)));
static uint8_t txBuffer[AUX_BUFFER_SIZE];
static uint32_t rxPosition = 0;                       // next byte which will be read
static uint32_t txStart = 0, txCount = 0;             // data which were not sent yet
static uint32_t txActive = 0;                         // part of it which is transferred at the moment
static int rxChannel = -1, txChannel = -1;

static void receive(uint32_t position)
{
  dma_channel_config config = dma_channel_get_default_config(rxChannel);
  channel_config_set_transfer_data_size(&config, DMA_SIZE_8);
  channel_config_set_read_increment(&config, false);
  channel_config_set_write_increment(&config, true);
  channel_config_set_ring(&config, true, AUX_BUFFER_BITS);
  channel_config_set_dreq(&config, uart_get_dreq(AUX_UART, false));
  dma_channel_configure(rxChannel, &config, rxBuffer + position, &uart_get_hw(AUX_UART)->dr, ENDLESS, true);
}

static uint32_t receivedPosition()
{
  return ((uintptr_t)dma_channel_hw_addr(rxChannel)->write_addr - (uintptr_t)rxBuffer) % AUX_BUFFER_SIZE;
}

void AuxSerial::begin(unsigned long baud)
{
  if (rxChannel >= 0) {
    flush();
    uart_set_baudrate(AUX_UART, baud);
    return;
  }
  uart_init(AUX_UART, baud);                          // 8N1, also activates the requests for the DMA controller
  gpio_set_function(AUX_TX_PIN, GPIO_FUNC_UART);
  gpio_set_function(AUX_RX_PIN, GPIO_FUNC_UART);
  rxChannel = dma_claim_unused_channel(true);
  txChannel = dma_claim_unused_channel(true);
  receive(0);
}

int AuxSerial::available()
{
  if (rxChannel < 0) return 0;
  send();
  if (!dma_channel_is_busy(rxChannel)) receive(receivedPosition());    // the number of transfers was reached
  return (receivedPosition() + AUX_BUFFER_SIZE - rxPosition) % AUX_BUFFER_SIZE;
}

int AuxSerial::peek()
{
  return available() ? rxBuffer[rxPosition] : -1;
}

int AuxSerial::read()
{
  int c = peek();
  if (c >= 0) rxPosition = (rxPosition + 1) % AUX_BUFFER_SIZE;
  return c;
}

void AuxSerial::send()
{
  if (dma_channel_is_busy(txChannel)) return;
  txStart = (txStart + txActive) % AUX_BUFFER_SIZE;
  txCount -= txActive;
  txActive = min(txCount, AUX_BUFFER_SIZE - txStart);
  if (!txActive) return;
  dma_channel_config config = dma_channel_get_default_config(txChannel);
  channel_config_set_transfer_data_size(&config, DMA_SIZE_8);
  channel_config_set_read_increment(&config, true);
  channel_config_set_write_increment(&config, false);
  channel_config_set_dreq(&config, uart_get_dreq(AUX_UART, true));
  dma_channel_configure(txChannel, &config, &uart_get_hw(AUX_UART)->dr, txBuffer + txStart, txActive, true);
}

size_t AuxSerial::write(const uint8_t *data, size_t length)
{
  if (txChannel < 0) return 0;
  for (size_t i = 0; i < length; i++) {
    while (txCount >= AUX_BUFFER_SIZE) send();
    txBuffer[(txStart + txCount++) % AUX_BUFFER_SIZE] = data[i];
  }
  send();
  return length;
}

bool AuxSerial::idle()
{
  if (txChannel < 0) return true;
  send();
  return !txCount;
}

void AuxSerial::flush()
{
  if (txChannel < 0) return;
  while (!idle()) { }
  uart_tx_wait_blocking(AUX_UART);
}

#endif
