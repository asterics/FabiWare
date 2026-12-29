/*
  Runs the firmware logic (parser, commands, reports, profile storage, input sources, triggers) on a PC. Only the hardware drivers are replaced.
  Reads a script from stdin, writes the serial output of the device and all HID actions ("HID ...") to stdout.

  Script lines:
    AT ...           is sent to the serial interface of the device
    !press b1        input becomes active: b1-b5, bl, br, sip, puff, strongsip, strongpuff, up, down, left, right
    !release b1
    !pressure 450    raw value of the pressure sensor (512 = no pressure)
    !stick -30 100   raw values of the stick (x y)
    !tones           report the tones of the buzzer
    !wait 500        time passes (in milliseconds)
    !reboot          restart, stored profiles are kept
    !file /p/f a|b   writes a file with the lines a and b to the file system of the device
    # comment
  Program argument "nosensors" simulates a device without sensors
*/
#include "../../src/FabiWare.h"
#include "../../src/sensors.h"
#include "../../src/tone.h"
#include "../../src/display.h"
#include "../../src/keys.h"
#include "../../src/modes.h"
#include "../../src/parser.h"
#include "../../src/reporting.h"
#include "../../src/actions.h"
#include "../../src/input/sources.h"
#include "../../src/input/triggers.h"
#include <LittleFS.h>

uint32_t simulatedTime = 0;
int simulatedPins[64];
SerialStub Serial;
FS LittleFS;
TwoWire Wire, Wire1;

char moduleName[] = MODULE_NAME;
alarm_pool_t *app_alarm_pool;
uint8_t addonUpgrade;
struct CurrentSensorDataCore1 currentSensorDataCore1;
recursive_mutex_t sensorAccessMutex;
struct CurrentState currentState;
struct ProfileSettings profileSettings;
uint8_t workingmem[WORKINGMEM_SIZE];
#include "defaults.inc"   // defaultProfileSettings and globalSettings, extracted from src/main.cpp by test/run.sh

static bool sensors = true;

// --- drivers ---
#define LOG(...) do { printf("HID "); printf(__VA_ARGS__); printf("\r\n"); } while (0)
int8_t input_map[NUMBER_OF_PHYSICAL_BUTTONS] = {1, 2, 3, 4, 5};
uint8_t dragRecordingState; int16_t dragRecordingX, dragRecordingY;
void keyboardPrint(char *t) { LOG("write %s", t); }
void keyboardReleaseAll() {}
void mousePress(uint8_t b) { LOG("mouse press %d", b); }
void mouseRelease(uint8_t b) { LOG("mouse release %d", b); }
void mouseToggle(uint8_t b) { LOG("mouse toggle %d", b); }
void mouseScroll(int8_t s) { LOG("scroll %d", s); }
void mouseMove(int x, int y) { static bool moving; if ((x || y) && !moving) LOG("mouse move"); moving = x || y; }
void joystickAxis(int, int) {}
void joystickButton(uint8_t n, int v) { LOG("joystick button %d %d", n, v); }
void joystickHat(int) {}
void pressKeys(char *t) { LOG("key press %s", t); }
void holdKeys(char *t) { LOG("key hold %s", t); }
void releaseKeys(char *t) { LOG("key release %s", t); }
void toggleKeys(char *t) { LOG("key toggle %s", t); }
void release_all_keys() {}
void release_all() { stop_IR_command(); }
void printKeyboardLayout() { Serial.println("en_US"); }
int8_t setKeyboardLayout(char *) { return 1; }
bool isBluetoothConnected() { return false; }
void record_IR_command(char *) {}
void play_IR_command(char *n) { LOG("ir play %s", n); }
void hold_IR_command(char *n) { LOG("ir hold %s", n); }
void stop_IR_command() {}
void list_IR_commands() {}
uint8_t delete_IR_command(char *) { return 1; }
static uint32_t irTimeout = IR_EDGE_TIMEOUT_US;
void set_IR_timeout(uint32_t t) { irTimeout = t; }
uint32_t get_IR_timeout() { return irTimeout; }
void wipe_IR_commands() {}
forceSensor_type_t getForceSensorType() { return sensors ? FORCE_INTERNAL_ADC : FORCE_NONE; }
pressureSensor_type_t getPressureSensorType() { return sensors ? PRESSURE_DPS310 : PRESSURE_NONE; }
bool buttonSensorAvailable() { return false; }
void startSensorCalibration() { LOG("calibrate"); }
void setSensorBoard(int) {}
void displayUpdate() {}
void displayClear() {}
void displayMessage(char *) {}
void pauseDisplayUpdates(uint8_t) {}
void initBlink(uint8_t, uint8_t) {}
void updateLeds() {}

// --- buzzer: the real src/tone.cpp is used, tones are reported after "!tones" ---
static bool showTones = false;
static struct { alarm_id_t id; uint32_t time; alarm_callback_t callback; void *data; } alarms[16];
alarm_id_t alarm_pool_add_alarm_in_us(alarm_pool_t *, uint64_t us, alarm_callback_t callback, void *data, bool) {
  static alarm_id_t id = 0;
  for (auto &a : alarms) if (!a.id) { a = {++id, simulatedTime + (uint32_t)(us / 1000), callback, data}; return id; }
  return -1;
}
bool alarm_pool_cancel_alarm(alarm_pool_t *, alarm_id_t id) {
  for (auto &a : alarms) if (a.id == id) { a.id = 0; return true; }
  return false;
}
static void runAlarms() {
  for (auto &a : alarms) if (a.id && (int32_t)(simulatedTime - a.time) >= 0) { alarm_id_t id = a.id; a.id = 0; a.callback(id, a.data); }
}
static float pwmDivider = 1; static uint32_t pwmWrap, toneStart, toneFrequency;
void pwm_set_clkdiv(uint32_t, float d) { pwmDivider = d; }
void pwm_set_wrap(uint32_t, uint16_t w) { pwmWrap = w; }
void pwm_set_enabled(uint32_t, bool on) {   // frequency, start time and duration of every tone
  if (toneFrequency && showTones) printf("TONE %u Hz, %u ms at %u\r\n", toneFrequency, simulatedTime - toneStart, toneStart);
  toneFrequency = on ? (uint32_t)lround(125000000.0 / pwmDivider / (pwmWrap + 1)) : 0;
  toneStart = simulatedTime;
}

// --- main loop, see src/main.cpp ---
static void boot() {
  profileSettings = defaultProfileSettings;
  loadDefaultTriggers();
  initStorage();
  if (!loadLastActiveProfile()) loadProfile(0, false);
}

static int deadzone(int v, int dz) { return v > dz ? v - dz : (v < -dz ? v + dz : 0); }

static void loop() {
  runAlarms();
  if (!sourcesReady() && currentSensorDataCore1.initDone) {
    resolveLegacyButtons();
    initSensorSources();
  }
  if (simulatedTime % UPDATE_INTERVAL == 0) {
    currentState.xRaw = currentSensorDataCore1.xRaw;
    currentState.yRaw = currentSensorDataCore1.yRaw;
    currentState.pressure = currentSensorDataCore1.pressure;
    applyOrientation();
    currentState.x = deadzone(currentState.xRaw, profileSettings.dx);
    currentState.y = deadzone(currentState.yRaw, profileSettings.dy);
    currentState.force = sqrt(currentState.x * currentState.x + currentState.y * currentState.y);
    currentState.angle = atan2(currentState.y, currentState.x);
    handleUserInteraction();
    reportValues();
    updateTones();
  }
  simulatedTime++;
}

static void setInputState(const char *id, bool active) {
  struct CurrentSensorDataCore1 &s = currentSensorDataCore1;
  if (!strcmp(id, "bl")) simulatedPins[PIN_WIRE1_SDA_ & 63] = !active;
  else if (!strcmp(id, "br")) simulatedPins[PIN_WIRE1_SCL_ & 63] = !active;
  else if (id[0] == 'b') simulatedPins[atoi(id + 1)] = !active;
  else if (!strcmp(id, "sip")) s.pressure = active ? 350 : 512;
  else if (!strcmp(id, "puff")) s.pressure = active ? 650 : 512;
  else if (!strcmp(id, "strongsip")) s.pressure = active ? 0 : 512;
  else if (!strcmp(id, "strongpuff")) s.pressure = active ? 900 : 512;
  else if (!strcmp(id, "up")) s.yRaw = active ? -400 : 0;
  else if (!strcmp(id, "down")) s.yRaw = active ? 400 : 0;
  else if (!strcmp(id, "left")) s.xRaw = active ? -400 : 0;
  else if (!strcmp(id, "right")) s.xRaw = active ? 400 : 0;
}

static void run(int ms) { while (ms-- > 0) loop(); }

int main(int argc, char **argv) {
  sensors = !(argc > 1 && !strcmp(argv[1], "nosensors"));
  for (int &pin : simulatedPins) pin = HIGH;
  currentSensorDataCore1.pressure = 512;
  currentState.currentBattPercent = -1;
  initSources();
  boot();
  setvbuf(stdout, NULL, _IOLBF, 0);
  char line[1024];
  while (fgets(line, sizeof(line), stdin)) {
    line[strcspn(line, "\r\n")] = 0;
    if (!strncmp(line, "!press ", 7)) setInputState(line + 7, true);
    else if (!strncmp(line, "!release ", 9)) setInputState(line + 9, false);
    else if (!strncmp(line, "!pressure ", 10)) currentSensorDataCore1.pressure = atoi(line + 10);
    else if (!strncmp(line, "!stick ", 7)) sscanf(line + 7, "%d %d", &currentSensorDataCore1.xRaw, &currentSensorDataCore1.yRaw);
    else if (!strncmp(line, "!wait ", 6)) run(atoi(line + 6));
    else if (!strcmp(line, "!ready")) currentSensorDataCore1.initDone = true;
    else if (!strcmp(line, "!reboot")) boot();
    else if (!strcmp(line, "!tones")) showTones = true;
    else if (!strncmp(line, "!file ", 6)) {
      char *text = strchr(line + 6, ' ');
      *text++ = 0;
      SensorAccess access;
      File f = LittleFS.open(line + 6, "w");
      for (char *l = strtok(text, "|"); l; l = strtok(NULL, "|")) f.println(l);
      f.close();
    }
    else if (*line && *line != '#') {
      for (char *p = line; *p; p++) parseByte(*p);
      parseByte('\r'); parseByte('\n');
      run(5);
    }
  }
  return 0;
}
