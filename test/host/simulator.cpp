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
    !reboot          power off and on, stored profiles are kept
    !wakeup          restart after sleep mode
    !dns <hex>       request for the name server of the access point, prints the answer
    !flash           firmware update: restart, the Bluetooth library has lost its keys, the file system is kept
    !bt pair 0-A1B2C3D4E5F6     a Bluetooth host connects and pairs (only if no other one is connected)
    !bt pairtemp 0-A1B2C3...    the same, but the pairing is not stored (no "bonding")
    !bt connect 0-A1B2C3D4E5F6  a Bluetooth host connects with the key of its former pairing, even if it was removed from the device
    !bt disconnect              the connected host ends the connection
    !bt name <name>             name which is sent by the connected hosts if the device asks for it
    !file /p/f a|b   writes a file with the lines a and b to the file system of the device
    !serve 8124      starts the web server (http://127.0.0.1:8124), the program runs in real time from now on
                     (another address for the browser can be added, if requests are forwarded: !serve 8124 10.1.1.1)
    # comment
  Only FLipMouse (compiled with -DFLIPMOUSE), its Bluetooth module is replaced. Everything it receives is printed as "ESP <line>":
    !esp <line>      the module sends a line
    !espversion 0.5  the module answers to $ID with this version from now on (at the start: 0.5.0). "none": no answer
    !usb <hex>       binary data are sent to the serial interface of the device (only after AT BR 2)
    !usb close       the program on the PC closes the serial interface ("open": opens it)
    !connect 8125    connects the serial interface of the module with this TCP port of the PC, e.g. an emulated ESP32. The program runs in real time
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
#include "../../src/pairings.h"
#include "../../src/accesspoint.h"
#include "../../src/blejoystick.h"
#include "../../src/webserver.h"
#include "../../src/dns.h"
#include "../../src/btmodule.h"
#include <vector>
#include <LittleFS.h>
#include <poll.h>
#include <functional>
#include <deque>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>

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
int8_t input_map[NUMBER_OF_PHYSICAL_BUTTONS] = {
  1, 2, 3,
  #if NUMBER_OF_PHYSICAL_BUTTONS > 3
    4, 5
  #endif
};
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
#ifndef FLIPMOUSE
  bool isBluetoothConnected() { return false; }
#endif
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
static bool showDisplay = false;            // see !tones
void displayUpdate() {}
void displayClear() {}
void displayMessage(char *t) { if (showDisplay) LOG("display %s", t); }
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

#ifndef FLIPMOUSE
// --- Bluetooth hosts, reported as "BT ..." ---
static std::vector<HostAddress> pairings;     // kept after a restart, but not after flashing the firmware
static bool rootKeyCreated = false;           // like pairings
static HostConnection host;
static std::string hostName;
static bool sameHost(const HostAddress &a, const HostAddress &b) { return a.type == b.type && !memcmp(a.bytes, b.bytes, 6); }
static void printHost(const char *text) {
  const uint8_t *b = host.address.bytes;
  printf("BT %s %d-%02X%02X%02X%02X%02X%02X at %u\r\n", text, host.address.type, b[0], b[1], b[2], b[3], b[4], b[5], simulatedTime);
}
void btInitPairings() {}
void changeBleJoystick(bool on) { if (on != bleJoystickEnabled()) LOG("bluetooth joystick %d", on); storeBleJoystick(on); console.println("OK"); }
bool bleJoystickApplied() { return true; }
uint8_t btGetPairings(HostAddress *list, uint8_t maximum) {
  uint8_t n = 0;
  for (auto &p : pairings) if (n < maximum) list[n++] = p;
  return n;
}
void btRemovePairing(const HostAddress *a) {
  if (!sensorAccessMutex.count) { fprintf(stderr, "pairing is removed without SensorAccess\n"); abort(); }
  for (size_t i = 0; i < pairings.size(); i++) if (sameHost(pairings[i], *a)) pairings.erase(pairings.begin() + i--);
}
void btGetConnection(HostConnection *c) { *c = host; }
void btDisconnect() { printHost("refused"); host.state = BT_DISCONNECTED; }
uint8_t btGetItem(uint8_t item, uint8_t *data) {
  if (item == BT_ITEM_ROOT_KEY && rootKeyCreated) { memset(data, 0x55, 16); return 16; }
  if (item < BT_ITEM_PAIRINGS || item - BT_ITEM_PAIRINGS >= (int)pairings.size()) return 0;
  const HostAddress &a = pairings[item - BT_ITEM_PAIRINGS];
  data[0] = a.type; memcpy(data + 1, a.bytes, 6);
  return 7;
}
void btRestoreItem(uint8_t item, const uint8_t *data, uint8_t length) {
  if (!sensorAccessMutex.count) { fprintf(stderr, "keys are restored without SensorAccess\n"); abort(); }
  if (item == BT_ITEM_ROOT_KEY) { rootKeyCreated = true; return; }
  if (length != 7) abort();
  HostAddress a;
  a.type = data[0]; memcpy(a.bytes, data + 1, 6);
  pairings.push_back(a);
}
void btItemsRestored() {}
void btReadHostName() { snprintf(host.name, sizeof(host.name), "%s", hostName.c_str()); }

static void bluetoothCommand(char *text) {
  HostAddress a;
  unsigned type, b[6];
  if (!strcmp(text, "disconnect")) { host.state = BT_DISCONNECTED; return; }
  if (!strncmp(text, "name ", 5)) { hostName = text + 5; return; }
  bool pair = !strncmp(text, "pair", 4), store = !strncmp(text, "pair ", 5);
  if (host.state != BT_DISCONNECTED || sscanf(strchr(text, ' '), "%u-%2x%2x%2x%2x%2x%2x", &type, b, b + 1, b + 2, b + 3, b + 4, b + 5) != 7) return;
  a.type = type;
  for (int i = 0; i < 6; i++) a.bytes[i] = b[i];
  bool known = false;
  for (auto &p : pairings) if (sameHost(p, a)) known = true;
  uint16_t number = host.number + 1;
  host = HostConnection{};
  host.state = BT_CONNECTING;
  host.number = number;
  host.address = a;
  // same order as the events of the Bluetooth library
  std::vector<std::function<void()>> steps = {
    [&] { host.state = known ? BT_PAIRED_HOST : BT_UNKNOWN_HOST; },
    [&] { if (pair) host.pairingStarted = true; else host.keyRequested = true; },
    [&] { if (!pair && !known) host.state = BT_DISCONNECTED; },   // the key is not accepted
    [&] {
      if (!pair) return;
      host.pairingComplete = true;
      if (!store) return;
      if (!known) {
        if (pairings.size() >= MAX_PAIRINGS) pairings.erase(pairings.begin());   // like the Bluetooth library
        pairings.push_back(a);
      }
      host.state = BT_PAIRED_HOST;
      host.pairingStored = true;
    }
  };
  updatePairings(simulatedTime);
  for (auto &step : steps) {
    if (host.state == BT_DISCONNECTED) return;
    step();
    updatePairings(simulatedTime);
  }
  if (host.state != BT_DISCONNECTED) printHost("connected");
}

// --- Wi-Fi access point, reported as "WIFI ...". The web server is only available after "!serve" ---
static bool poweredOn = true;
bool apStart(const char *name, IPAddress, IPAddress) {
  printf("WIFI on %s at %u\r\n", name, simulatedTime);
  simulatedTime += 300;       // starting the radio takes some time
  return true;
}
void apUpdate() {}
void apStop() { printf("WIFI off at %u\r\n", simulatedTime); }
bool apPoweredOn() { return poweredOn; }
uint16_t apDeviceNumber() { return 0xABCD; }

#else
// --- Bluetooth module of the FLipMouse ---
static bool poweredOn = true;
bool apPoweredOn() { return poweredOn; }
AuxSerial Serial_AUX;
static std::deque<uint8_t> fromModule;
static std::string toModule, moduleVersion = "0.5.0";
static int moduleSocket = -1;
static double sendTime = 0;                        // when everything was sent with 115200 baud

static void moduleSends(const char *text) { for (; *text; text++) fromModule.push_back(*text); fromModule.push_back('\r'); fromModule.push_back('\n'); }
void AuxSerial::begin(unsigned long) {}
int AuxSerial::available() {
  uint8_t data[4096];
  ssize_t n = (moduleSocket >= 0) ? recv(moduleSocket, data, sizeof(data), MSG_DONTWAIT) : 0;
  for (ssize_t i = 0; i < n; i++) fromModule.push_back(data[i]);
  return fromModule.size();
}
int AuxSerial::peek() { return available() ? fromModule.front() : -1; }
int AuxSerial::read() { int c = peek(); if (c >= 0) fromModule.pop_front(); return c; }
bool AuxSerial::idle() { return simulatedTime >= sendTime; }
void AuxSerial::flush() {}
void AuxSerial::send() {}
size_t AuxSerial::write(const uint8_t *data, size_t length) {
  sendTime = max(sendTime, (double)simulatedTime) + length * 10 / 115.2;
  if (moduleSocket >= 0) {
    for (size_t sent = 0; sent < length; ) { ssize_t n = ::send(moduleSocket, data + sent, length - sent, 0); if (n < 0) exit(1); sent += n; }
    return length;
  }
  for (size_t i = 0; i < length; i++) {
    if (data[i] == '\r') continue;
    if (data[i] != '\n') { toModule += data[i]; continue; }
    if (toModule == "$ID") { if (moduleVersion != "none") moduleSends(("ESP32miniBT_v" + moduleVersion).c_str()); }
    else if (toModule != "$GC") printf("ESP %s\r\n", toModule.c_str());
    toModule = "";
  }
  return length;
}
bool isBluetoothAvailable() { return true; }
void resetBTModule(int downloadMode) { LOG("reset module %d", downloadMode); fromModule.clear(); restartedBTModule(); }
void restartBTModule() { LOG("restart module"); fromModule.clear(); restartedBTModule(); }
void unpairAllBT() { beginBTModuleMessage(); Serial_AUX.println("$DP"); }

static void connectModule(int port) {
  moduleSocket = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address = {};
  address.sin_family = AF_INET; address.sin_port = htons(port); address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (connect(moduleSocket, (sockaddr *)&address, sizeof(address))) { perror("connect"); exit(1); }
  int on = 1;
  setsockopt(moduleSocket, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
  restartedBTModule();
  realTime = true;
}
#endif

// --- main loop, see src/main.cpp ---
static void boot() {
  profileSettings = defaultProfileSettings;
  #ifdef FLIPMOUSE
    fromModule.clear();
    restartedBTModule();
  #else
    stopAccessPoint();
  #endif
  checkAccessPointButton();
  loadDefaultTriggers();
  initStorage();
  initBleJoystick();
  if (!loadLastActiveProfile()) loadProfile(0, false);
  #ifndef FLIPMOUSE
    host.state = BT_DISCONNECTED;
    restorePairings();
    rootKeyCreated = true;
    initPairings();
  #endif
}

static int deadzone(int v, int dz) { return v > dz ? v - dz : (v < -dz ? v + dz : 0); }

static void loop() {
  runAlarms();
  #ifdef FLIPMOUSE
    if (addonUpgrade == BTMODULE_UPGRADE_BOOTLOADER) {   // see performAddonUpgrade()
      Serial.polled = true;
      bool active = passThroughBTModule();
      Serial.polled = false;
      if (!active) { addonUpgrade = BTMODULE_UPGRADE_IDLE; resetBTModule(0); }
      fflush(stdout);
      simulatedTime++;
      return;
    }
    updateBTModule();
  #endif
  Serial.polled = true;
  receiveCommands();
  Serial.polled = false;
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
    #ifndef FLIPMOUSE
      updatePairings(simulatedTime);
    #endif
    updateAccessPoint(simulatedTime);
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

/** Reads the next line of the script. After "!serve" the program is running until it arrives. */
static bool readLine(char *line, int size) {
  static timespec last;
  pollfd input = {0, POLLIN, 0};
  while (realTime && poll(&input, 1, 1) == 0) {
    timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long ms = last.tv_sec ? (now.tv_sec - last.tv_sec) * 1000 + now.tv_nsec / 1000000 - last.tv_nsec / 1000000 : 1;
    if (ms > 0) { last = now; run(min(ms, 100L)); }
  }
  return fgets(line, size, stdin);
}

int main(int argc, char **argv) {
  sensors = !(argc > 1 && !strcmp(argv[1], "nosensors"));
  for (int &pin : simulatedPins) pin = HIGH;
  currentSensorDataCore1.pressure = 512;
  currentState.currentBattPercent = -1;
  initSources();
  boot();
  setvbuf(stdout, NULL, _IOLBF, 0);
  char line[8192];
  setvbuf(stdin, NULL, _IONBF, 0);
  while (readLine(line, sizeof(line))) {
    line[strcspn(line, "\r\n")] = 0;
    if (!strncmp(line, "!press ", 7)) setInputState(line + 7, true);
    else if (!strncmp(line, "!release ", 9)) setInputState(line + 9, false);
    else if (!strncmp(line, "!pressure ", 10)) currentSensorDataCore1.pressure = atoi(line + 10);
    else if (!strncmp(line, "!stick ", 7)) sscanf(line + 7, "%d %d", &currentSensorDataCore1.xRaw, &currentSensorDataCore1.yRaw);
    else if (!strncmp(line, "!wait ", 6)) run(atoi(line + 6));
    else if (!strcmp(line, "!ready")) currentSensorDataCore1.initDone = true;
    else if (!strcmp(line, "!reboot")) boot();
    else if (!strcmp(line, "!wakeup")) { poweredOn = false; boot(); poweredOn = true; }
    else if (!strcmp(line, "!tones")) showTones = showDisplay = true;
    #ifdef FLIPMOUSE
    else if (!strncmp(line, "!esp ", 5)) { moduleSends(line + 5); run(5); }
    else if (!strncmp(line, "!espversion ", 12)) moduleVersion = line + 12;
    else if (!strncmp(line, "!connect ", 9)) connectModule(atoi(line + 9));
    else if (!strcmp(line, "!usb open")) Serial.connected = true;
    else if (!strcmp(line, "!usb close")) Serial.connected = false;
    else if (!strncmp(line, "!usb ", 5)) for (unsigned i = 5, value; sscanf(line + i, "%2x", &value) == 1; i += 2) Serial.input.push_back(value);
    #else
    else if (!strncmp(line, "!dns ", 5)) {
      static const uint8_t address[4] = {PORTAL_ADDRESS};
      std::vector<uint8_t> data(512);         // on the heap: access beyond the end is detected
      uint16_t length = 0;
      for (unsigned value; sscanf(line + 5 + 2 * length, "%2x", &value) == 1; ) data[length++] = value;
      std::vector<uint8_t> packet(data.begin(), data.begin() + length);
      packet.resize(length + 16);
      length = createDnsAnswer(packet.data(), length, packet.size(), address);
      printf("DNS ");
      for (int i = 0; i < length; i++) printf("%02x", packet[i]);
      printf("\r\n");
    }
    else if (!strcmp(line, "!flash")) { pairings.clear(); rootKeyCreated = false; boot(); }
    else if (!strncmp(line, "!bt ", 4)) bluetoothCommand(line + 4);
    else if (!strncmp(line, "!serve ", 7)) {
      char address[24];
      snprintf(address, sizeof(address), "127.0.0.1:%d", atoi(line + 7));
      sscanf(line + 7, "%*d %23s", address);
      stopWebServer();
      startWebServer(atoi(line + 7), address);
      realTime = true;
    }
    #endif
    else if (!strncmp(line, "!file ", 6)) {
      char *text = strchr(line + 6, ' ');
      *text++ = 0;
      SensorAccess access;
      File f = LittleFS.open(line + 6, "w");
      for (char *l = strtok(text, "|"); l; l = strtok(NULL, "|")) f.println(l);
      f.close();
    }
    else if (*line && *line != '#') {
      uint8_t former = console.select(PORT_MASK(PORT_USB));
      for (char *p = line; *p; p++) parseByte(PORT_USB, *p);
      parseByte(PORT_USB, '\r'); parseByte(PORT_USB, '\n');
      console.select(former);
      run(5);
    }
  }
  return 0;
}
