/*
  Tests of the reports which are sent to the Bluetooth module of the FLipMouse (src/bluetooth.cpp), see test/run.sh
*/
#include "../../src/FabiWare.h"
#include <vector>

uint32_t simulatedTime = 1000;
int simulatedPins[64];
SerialStub Serial;
TwoWire Wire, Wire1;
recursive_mutex_t sensorAccessMutex;
uint8_t addonUpgrade;

// keyboard layouts of the Arduino library, not tested here
#define pgm_read_byte(address) (*(address))
#define SHIFT           0x80
#define ALT_GR          0xC0
#define ISO_KEY         0x64
#define ISO_REPLACEMENT 0x32
const uint8_t *getKeyboardLayout() { static uint8_t layout[128]; return layout; }

#include "../../src/bluetooth.cpp"

AuxSerial Serial_AUX;
static std::vector<int> sent;
static int prepared = 0;                      // number of reports which can't be inserted into a line for the web GUI
void AuxSerial::begin(unsigned long) {}
int AuxSerial::available() { return 0; }
int AuxSerial::read() { return -1; }
int AuxSerial::peek() { return -1; }
void AuxSerial::flush() {}
size_t AuxSerial::write(const uint8_t *data, size_t length) { sent.insert(sent.end(), data, data + length); return length; }
void beginBTModuleMessage() { prepared++; }
void restartedBTModule() {}
bool passThroughBTModule() { return false; }

static int failed = 0;
#define CHECK(x) do { if (!(x)) { printf("FAILED (line %d): %s\n", __LINE__, #x); failed++; } } while (0)

/** @return byte of the last joystick report: 0-5 axes, 6 hat, 7-10 buttons */
static int report(int number) {
  CHECK(sent.size() == 14 && sent[0] == 0xFD && sent[2] == 0x01 && prepared == 1);
  int value = (sent.size() == 14) ? sent[3 + number] : -1;
  return value;
}
static void reset() { sent.clear(); prepared = 0; }
static int axis(int number, int value) { reset(); joystickBTAxis(number, value); return (int8_t)report(number); }
static int hat(int angle) { reset(); joystickBTHat(angle); return report(6); }

int main() {
  for (int i = 0; i < 6; i++) {
    CHECK(axis(i, 0) == -127);
    CHECK(axis(i, 1023) == 127);
    CHECK(axis(i, 256) < -60 && axis(i, 256) > -66);
    CHECK(axis(i, 768) > 60 && axis(i, 768) < 66);
    CHECK(axis(i, -500) == -127 && axis(i, 5000) == 127);
    CHECK(axis(i, 512) == 0);                 // rest position
  }
  axis(1, 1023);                              // axes are independent
  CHECK(axis(0, 0) == -127 && (int8_t)report(1) == 127 && report(2) == 0);
  reset(); joystickBTAxis(6, 100); joystickBTAxis(-1, 100); CHECK(sent.empty());

  for (int i = 0; i < 8; i++) CHECK(hat(i * 45) == i + 1);
  CHECK(hat(360) == 1 && hat(-1) == 0);
  hat(90); reset(); joystickBTHat(400); CHECK(report(6) == 3);     // invalid: unchanged

  for (int i = 1; i <= 32; i++) {
    reset(); joystickBTButton(i, 1); CHECK(report(7 + (i - 1) / 8) == 1 << ((i - 1) % 8));
    reset(); joystickBTButton(i, 0); CHECK(report(7 + (i - 1) / 8) == 0);
  }

  reset(); mouseBTPress(1);
  CHECK(sent.size() == 9 && sent[0] == 0xFD && sent[2] == 0x03 && sent[3] == 1 && prepared == 1);

  printf(failed ? "Bluetooth reports: %d tests failed\n" : "Bluetooth reports: all tests passed\n", failed);
  return failed != 0;
}
