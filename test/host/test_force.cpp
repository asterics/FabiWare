/*
  Tests the driver of the force sensor (src/sensors/Force_NAU7802.cpp) with a simulated sensor:
  pauses (the other core writes to the flash memory) and failed transfers must not lead to wrong values.
*/
#include "../../src/sensors/Force_NAU7802.h"

uint32_t simulatedTime = 0;
int simulatedPins[64];
SerialStub Serial;
TwoWire Wire, Wire1;
LoadcellSensor XS, YS;

#define TEST_PIN 5
#define CONVERSION_TIME 3125        // us
#define TRANSFER_TIME 100           // us
static const int32_t RAW[2] = {400000, -200000};

static struct {
  uint32_t time = 0, nextConversion = CONVERSION_TIME;
  int channel = 0;
  bool mixed = false;               // channel was changed during the current conversion
  int32_t value = 0;
} chip;
static uint32_t pauseBeforeRead = 0, pauseAfterRead = 0, pauseAfterSwitch = 0;
static bool readFails = false, switchFails = false;

static void advance(uint32_t us) {
  chip.time += us;
  while (chip.time >= chip.nextConversion) {
    chip.value = chip.mixed ? (RAW[0] + RAW[1]) / 2 : RAW[chip.channel];
    chip.mixed = false;
    chip.nextConversion += CONVERSION_TIME;
    simulatedPins[TEST_PIN] = HIGH;
  }
  simulatedTime = chip.time / 1000;
  simulatedMicros = chip.time % 1000;
}

static void advance(uint32_t &pause, uint32_t us) { advance(us + pause); pause = 0; }

bool Adafruit_NAU7802::available() { advance(TRANSFER_TIME); return simulatedPins[TEST_PIN]; }

int32_t Adafruit_NAU7802::read() {
  advance(pauseBeforeRead, TRANSFER_TIME);
  if (readFails) { readFails = false; return -1; }
  int32_t value = chip.value;
  simulatedPins[TEST_PIN] = LOW;
  advance(pauseAfterRead, 0);
  return value;
}

bool Adafruit_NAU7802::setChannel(NAU7802_Channel channel) {
  advance(TRANSFER_TIME);
  if (switchFails) { switchFails = false; return false; }
  // assumption: a change during the first part of a conversion does not matter, because this is the usual case
  if ((int)channel != chip.channel) chip.mixed = chip.nextConversion - chip.time < CONVERSION_TIME / 3;
  chip.channel = channel;
  advance(pauseAfterSwitch, 0);
  return true;
}

static int checks = 0, failures = 0;
#define CHECK(condition, ...) do { checks++; if (!(condition)) { failures++; printf("FAILED line %d: %s ", __LINE__, #condition); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main() {
  ForceNAU7802 sensor(TEST_PIN);
  CHECK(sensor.init(), " ");
  ForceSample s{0, 0, 0};
  auto run = [&](int ms, const char *name, bool settled) {
    int values = 0;
    for (int i = 0; i < ms; i++) {
      advance(1000);
      ForceSample next = sensor.readForce();
      if (!next.hasData) continue;
      values++;
      s = next;
      if (settled && (abs(s.xRaw - RAW[0] / NAU_DIVIDER) > 1 || abs(s.yRaw - RAW[1] / NAU_DIVIDER) > 1)) {
        CHECK(false, "%s: x %d, y %d", name, s.xRaw, s.yRaw);
        return;
      }
    }
    CHECK(values > ms / 10, "%s: %d values", name, values);
  };
  run(500, "start", false);
  run(500, "usual operation", true);

  uint32_t pauseBetween = 0;
  uint32_t *pauses[] = {&pauseBetween, &pauseBeforeRead, &pauseAfterRead, &pauseAfterSwitch};
  const char *names[] = {"pause between two calls", "pause before reading", "pause after reading", "pause after changing the channel"};
  for (int p = 0; p < 4; p++) {
    for (uint32_t us = 0; us < 400000; us = us * 5 / 4 + 97) {
      *pauses[p] = us;
      advance(pauseBetween, 0);
      run(100, names[p], true);
      if (failures) break;
    }
  }
  for (int i = 0; i < 5; i++) {
    readFails = true;
    run(101, "failed reading", true);
    switchFails = true;
    run(101, "failed change of the channel", true);
  }

  // the pause is not regarded as time without movement
  pauseBeforeRead = 400000;
  XS.idleDetectionUsed = YS.idleDetectionUsed = true;
  bool skippedX = false, skippedY = false;
  for (int i = 0; i < 100; i++) {
    advance(1000);
    if (!sensor.readForce().hasData) continue;
    skippedX |= !XS.idleDetectionUsed;
    skippedY |= !YS.idleDetectionUsed;
  }
  CHECK(skippedX && skippedY, " ");
  CHECK(XS.idleDetectionUsed && YS.idleDetectionUsed, " ");

  printf("force sensor: %d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
