/*
  Tests of src/aux_serial.cpp with a simulated serial interface and DMA controller, see test/run.sh
*/
#include "../../src/FabiWare.h"
#include <deque>
#include <vector>

uint32_t simulatedTime = 0;
int simulatedPins[64];
SerialStub Serial;
TwoWire Wire, Wire1;
recursive_mutex_t sensorAccessMutex;

// --- simulated hardware. Functions of the Pico SDK which are used by aux_serial.cpp ---
typedef struct { uint32_t dr; } uart_hw_t;
static uart_hw_t uartHardware;
static uart_hw_t *uart1 = &uartHardware;
static uart_hw_t *uart_get_hw(uart_hw_t *u) { return u; }
#define DMA_SIZE_8 0
#define GPIO_FUNC_UART 2
struct dma_channel_config { bool readIncrement, writeIncrement, ringWrite; int ringBits, dreq; };
struct Channel { dma_channel_config config; uintptr_t write_addr; const volatile uint8_t *read; uint32_t count; };
static Channel channels[2];
static uint32_t endless = 0;                        // replaces the high number of transfers, if set
static int claimed = 0;
static unsigned long baudrate;
static std::deque<uint8_t> incoming;                // on the line
static std::vector<uint8_t> outgoing;

static int dma_claim_unused_channel(bool) { return claimed++; }
static dma_channel_config dma_channel_get_default_config(int) { return {true, false, false, 0, 0}; }
static void channel_config_set_transfer_data_size(dma_channel_config *, int) {}
static void channel_config_set_read_increment(dma_channel_config *c, bool on) { c->readIncrement = on; }
static void channel_config_set_write_increment(dma_channel_config *c, bool on) { c->writeIncrement = on; }
static void channel_config_set_ring(dma_channel_config *c, bool write, int bits) { c->ringWrite = write; c->ringBits = bits; }
static void channel_config_set_dreq(dma_channel_config *c, int dreq) { c->dreq = dreq; }
static int uart_get_dreq(uart_hw_t *, bool tx) { return tx ? 1 : 2; }
static void uart_init(uart_hw_t *, unsigned long baud) { baudrate = baud; }
static void uart_set_baudrate(uart_hw_t *, unsigned long baud) { baudrate = baud; }
static void gpio_set_function(int, int) {}
static void uart_tx_wait_blocking(uart_hw_t *) {}
static Channel *dma_channel_hw_addr(int channel) { return &channels[channel]; }
static void dma_channel_configure(int channel, const dma_channel_config *config, volatile void *write, const volatile void *read, uint32_t count, bool) {
  if (channels[channel].count) { printf("FAILED: DMA channel is still active\n"); exit(1); }
  if (endless && count == 0xFFFFFFFF) count = endless;
  channels[channel] = {*config, (uintptr_t)write, (const volatile uint8_t *)read, count};
}

/** one byte is transferred in each direction */
static void transfer() {
  for (Channel &c : channels) {
    if (!c.count) continue;
    if (c.config.dreq == 2) {                       // receive
      if (incoming.empty()) continue;
      *(uint8_t *)c.write_addr = incoming.front();
      incoming.pop_front();
      uintptr_t mask = (1 << c.config.ringBits) - 1;
      c.write_addr = (c.write_addr & ~mask) | ((c.write_addr + 1) & mask);
    }
    else if (c.config.dreq == 1) outgoing.push_back((uint8_t)*c.read++);
    c.count--;
  }
}
static bool dma_channel_is_busy(int channel) { transfer(); return channels[channel].count; }    // time passes while waiting

#include "../../src/aux_serial.cpp"

static int failed = 0;
#define CHECK(x) do { if (!(x)) { printf("FAILED (line %d): %s\n", __LINE__, #x); failed++; } } while (0)

static uint8_t value(uint32_t i) { return i * 7 + i / 251; }

/** @return true if the next bytes are received correctly */
static bool receiveBytes(uint32_t &number, uint32_t count) {
  for (uint32_t i = 0; i < count; i++) if (Serial_AUX.read() != value(number++)) return false;
  return true;
}

int main() {
  CHECK(Serial_AUX.available() == 0 && Serial_AUX.write('x') == 0 && Serial_AUX.idle());   // not started yet
  Serial_AUX.flush();
  Serial_AUX.begin(115200);
  CHECK(baudrate == 115200);
  CHECK(Serial_AUX.available() == 0 && Serial_AUX.read() == -1 && Serial_AUX.peek() == -1);

  // data are received while the program is blocked, e.g. by writing to the flash memory
  uint32_t sent = 0, received = 0;
  for (int round = 0; round < 20; round++) {
    uint32_t length = round % 2 ? AUX_BUFFER_SIZE - 1 : 3000 + 17 * round;
    for (uint32_t i = 0; i < length; i++) incoming.push_back(value(sent++));
    for (uint32_t i = 0; i < length + 10; i++) transfer();
    CHECK(Serial_AUX.available() == (int)length);
    CHECK(receiveBytes(received, length));
    CHECK(Serial_AUX.available() == 0);
  }

  // the maximum number of transfers was reached: reception continues at the same position
  channels[0].count = 5;
  for (int i = 0; i < 1000; i++) incoming.push_back(value(sent++));
  uint32_t all = 0;
  for (int i = 0; i < 20000 && all < 1000; i++) if (Serial_AUX.available()) { CHECK(receiveBytes(received, 1)); all++; }
  CHECK(all == 1000);

  // sending: different lengths, more than the size of the buffer
  std::vector<uint8_t> expected;
  uint32_t number = 0;
  for (uint32_t length : {1, 5, 300, 8000, 8191, 8192, 8193, 20000, 3}) {
    std::vector<uint8_t> data;
    for (uint32_t i = 0; i < length; i++) data.push_back(value(number++));
    CHECK(Serial_AUX.write(data.data(), length) == length);
    expected.insert(expected.end(), data.begin(), data.end());
    if (length == 300) { CHECK(!Serial_AUX.idle()); for (int i = 0; i < 400; i++) Serial_AUX.available(); CHECK(Serial_AUX.idle()); }
  }
  Serial_AUX.begin(500000);                         // remaining data are sent before
  CHECK(baudrate == 500000);
  CHECK(outgoing == expected && Serial_AUX.idle());

  printf(failed ? "serial connection: %d tests failed\n" : "serial connection: all tests passed\n", failed);
  return failed != 0;
}
