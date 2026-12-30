# Architecture

## Firmware

```
 sensors, buttons                                   serial interface / profile files
       │                                                       │
 input/sources.cpp   InputSource classes                 parser.cpp
       │  setInput(), addInput()                               │
 input/inputs.cpp    registry of all inputs             commands.cpp ─── settings
       │  input becomes active / inactive                      │  AT TR
 input/triggers.cpp  trigger tree, gestures, timeouts ── actions.cpp
                                                               │  performs the AT command
                                                        USB / Bluetooth HID, infrared, ...
```

| File | Content |
|---|---|
| `src/input/InputSource.h` | base class of everything a user can interact with |
| `src/input/sources.cpp` | the available sources: buttons, stick, pressure sensor, side buttons, and the list of all sources |
| `src/input/pressure_detector.h` | distinguishes sip, strong sip, puff and strong puff |
| `src/input/inputs.*` | registry of input names, debouncing, current state |
| `src/input/triggers.*` | notation and detection of triggers. No hardware access: can be tested on a PC |
| `src/actions.*` | `AT TR`, performing actions, learn mode, conversion of `AT BM` |
| `src/parser.*`, `src/commands.*` | reading lines and numbers from the serial interface, performing AT commands |
| `src/eeprom.*` | files in the flash memory: profiles, infrared commands. The files are described at the top of `eeprom.h` |
| `src/pairings.*` | paired Bluetooth devices of FABI: `AT BP`, preferred and blocked devices. No hardware access, the functions `bt...()` are in `src/bluetooth.cpp` |
| `src/console.*` | output of answers and reports to the connection which has sent the command (USB or web GUI), reading commands of both |
| `src/accesspoint.*` | Wi-Fi access of FABI: button 1 at startup, `AT WF`, timeout. Access to the hardware in `accesspoint_pico.cpp` |
| `src/webserver.*` | HTTP server for the web GUI, redirection of all other addresses to it (captive portal), WebSocket for AT commands |
| `src/btmodule.*` | FLipMouse: messages of the ESP32 Bluetooth module, which is responsible for paired devices, Wi-Fi and the web server there. Implements the functions of `pairings.h`, `accesspoint.h` and `webserver.h` which are used by other modules |
| `src/aux_serial.*` | FLipMouse: serial connection to the ESP32. Uses DMA, so that nothing gets lost while a profile is stored |
| `src/dns.*` | name server of the access point: every name leads to the device |
| `src/reporting.*` | `AT ID`, live reports, printing of profiles |
| `src/modes.*` | processing of a new set of sensor values, cursor and joystick movement |

### Adding a sensor

1. Derive a class from `InputSource` in `src/input/sources.cpp`:

```cpp
class ProximitySource : public InputSource {
public:
  ProximitySource() : InputSource("proximity", "proximity", "Proximity sensor // Annäherungssensor") {}
  const char *hardware() const override { return "VL53L0X"; }
  bool available() override { return proximityDetected(); }
  void begin() override { near = addInput("near", "Hand is near // Hand ist nahe", 20); }  // has to be stable for 20 ms
  void update(uint32_t now) override { setInput(near, proximityValue() < threshold, now); }
private:
  uint8_t near;
  int threshold = 100;
};
```

2. Create an object of the class and add its address to the list `sensorSources` in the same file.

That's all: `AT TR press(near) : CL` works, `AT ID` announces the sensor, live reports contain the input, and the GUI offers it
in the list, in the learn function and in the visualization. If the class also implements `channels()` and `params()`, the GUI
creates a tab with live values and sliders. A setting additionally needs its AT command in `commands.cpp` and a line in
`printCurrentProfile()`.

### Two cores

Core 1 reads the sensors (`loop1()` in `src/main.cpp`), core 0 does everything else. While flash memory is erased or written, core 1 is
stopped, up to several 100 ms. If this happened during a transfer with a sensor, it would fail, or the values of both axes of the stick
would be mixed up. Therefore every function which writes files (or uses `Wire1` on core 0) needs an object of the class `SensorAccess`
(`src/sensors.h`): it waits until core 1 has finished reading. The simulator stops with an error message if this was forgotten.

### Adding a command

Add it to the list `AT_COMMANDS` in `src/commands.h` (two letters and the type of the parameter) and describe it in the comment above.
The enum value `CMD_xx` and the table of the parser are created from this list. Then handle `CMD_xx` in `performCommand()`.
Numeric parameters are checked by the parser (0 to 32767).

### Web GUI on the device

`scripts/pack_webgui.py` runs before every build for FABI. It collects all files which are used by `webgui/index.html`, joins them to a single
page and compresses it (about 140 KB). A single page is necessary because loading 70 files via Wi-Fi is slow and fails if one of them gets lost.
Files with API keys are never packed. The script stops with an error message if one of these rules is not observed:

* Exported names have to be unique, imports can't rename them (`import {A as B}`).
* Images are found by their names, which must not be composed at runtime: write `'far eye'` and not `far ${name}`. Use `C.getImage(path)`.

**Captive portal:** after connecting to a network, phones and computers request a page with known content to find out if there is internet access.
The device answers all names with its own address and redirects all of these requests to the web GUI, therefore the system opens it.

**FLipMouse:** the web server and the packed web GUI are part of the ESP32 firmware
([esp32_mouse_keyboard](https://github.com/asterics/esp32_mouse_keyboard), v0.5.0 or higher). How to update it: see
"Changing and publishing the web GUI" below. The ESP32 sends every command of the web GUI as a line `WEB:<command>`, answers and reports are sent back as `$WT <line>`.

Two addresses are used, see `accesspoint.h`: Android only accepts a public address for the names, but browsers warn about unencrypted pages with
public addresses, therefore the web GUI has a private one. The redirection leads to `/start`, a very small page which forwards to the web GUI:
many programs in the background also follow redirections, they should not load the whole web GUI. The systems open the page
in different ways, e.g. in a restricted window (iOS, macOS, Android) or in the normal browser (Windows). In restricted windows, some
functions of browsers are missing. The web GUI must not depend on them if `C.GUI_IS_ON_DEVICE` is set:

* questions and messages: use `dialogUtil` instead of `confirm()` and `alert()`
* `localStorageService` works without storage, but remembers nothing
* without WebSocket, `wscomm.js` uses normal requests
* files can't be saved or selected, there is a hint in the tab of the profiles
* no internet connection: firmware update, demo profiles, creating voice messages and links to the manual are not available

`AT WF log` shows the last requests, this helps if the web GUI does not open on a certain phone.

Rules for the firmware:

* All output has to use `console` instead of `Serial`, otherwise it is missing in a web GUI which is connected via Wi-Fi.
* Core 0 also processes mouse, keyboard and Bluetooth: the web server must never wait. It only sends as much as fits into the send buffer.
* `WiFi.end()` and `WiFi.disconnect()` must not be used, they switch off Bluetooth, too.

### Storage of profiles

The active profile is kept in RAM (`profileSettings` and the list of triggers), all profiles are stored as text files containing AT commands.
A file is first written completely with a temporary name and then renamed, so a power failure can't destroy an existing profile. The number
of the file is the position in the list: moving and deleting renames files, and `initStorage()` closes gaps which remain if this was interrupted.

## Web GUI (`webgui/js_new`)

| File | Content |
|---|---|
| `communication/ATDevice.js` | the only interface to the device: profiles, settings, triggers, live data |
| `adapter/sercomm.js`, `wscomm.js`, `mockcomm.js` | connection using serial port, WebSocket (if the device hosts the web GUI), or simulated device |
| `adapter/lineProtocol.js` | commands and answers as text lines, for serial port and WebSocket |
| `util/triggerUtil.js` | notation of triggers (identical to the firmware), readable text, conversion of `AT BM` |
| `util/learnDetector.js` | finds the trigger that matches a recorded activity |
| `ui/views/TabProfiles.js` | list of profiles: activate, move, rename, delete, upload and download; profile test mode |
| `ui/views/TabActions.js` | list of actions ("when ... then ..."), grouped by sensors |
| `ui/modals/ActionEditModal.js` | dialog for one action with the sections "when" and "do this" |
| `ui/components/LearnPanel.js`, `TriggerEditor.js` | two ways to define a trigger: do it on the device (Auto-Learn mode), or select from lists after stopping this mode |
| `ui/components/ActionLearnPanel.js`, `util/actionDetector.js` | records keyboard, mouse or gamepad and finds the matching action |
| `ui/components/BluetoothDevices.js` | list of the paired Bluetooth devices in the tab "General" |
| `ui/components/WifiAccess.js` | Wi-Fi access in the tab "General": on/off, network name, address |
| `util/dialogUtil.js` | questions and messages, also if the dialogs of the browser are not available |
| `ui/components/SettingsRow.js` | one line of a list of settings: name, explanation, input element |
| `ui/components/HelpButton.js` | question mark next to a setting, shows an explanation |
| `ui/components/PositionVisualization.js` | live view of the stick with automatic scaling and the maximum values |
| `ui/modals/SetupWizard.js`, `util/calibrationUtil.js` | setup wizard: procedure, and calculation of the settings |
| `ui/views/TabSensor.js` | generic tab for sensors without a special view |

`C.getViews()` in `constantsGeneric.js` decides which tabs are visible, using the answer of `AT ID`.

### Setup wizard

The wizard measures what the user is able to do and calculates thresholds for sip and puff, the settings of the stick and the press times.
The settings of the stick depend on its use (`getStickSettings()`):

* actions: the deadzone is half of the maximum movement of the user; the weaker direction of each axis counts
* mouse: small deadzone; sensitivity according to the maximum movement, acceleration according to the steadiness of the user,
  aiming at the speed of the preset "moderate"
* joystick: small deadzone; sensitivity so that the maximum movement results in full deflection

The speed presets of the stick tab ("slow", "moderate", "fast") are defined in `C.STICK_SPEED_PRESETS`.
"moderate" is also used by the wizard (`MOUSE_REFERENCE`) and for new profiles (`defaultProfileSettings` in `src/main.cpp`), change them together.

It can be opened in the tabs of the stick, sip/puff and timings. A new part consists of entries in `PARTS` and `STEPS`
(`SetupWizard.js`) and a calculation in `calibrationUtil.js`.

* While measuring, learn mode is active, so the device performs no actions.
* Afterwards the new settings are active for trying them out, but not stored. Without confirmation, the former ones are restored
  after 60 seconds, because unsuitable settings could make it impossible to use the device.
* Steps without any input are skipped after 30 seconds, so that nobody has to click meanwhile.

### Working without a device

Start the local web server with `python3 scripts/serve_webgui.py` and open one of:

* `http://localhost:8123/?mock` - FABI with stick and pressure sensor
* `http://localhost:8123/?mock=flipmouse`
* `http://localhost:8123/?mock=buttons` - only buttons, no sensors
* `http://localhost:8123/?mock=custom` - with a sensor that is unknown to the GUI

The panel "Simulated device" contains all inputs, so everything including the learn function can be tried out.

### Changing and publishing the web GUI

The folder `webgui` of this repository is the source. The same page also exists in other places, these copies must never be edited directly:

| Copy | Updated by |
|---|---|
| FABI, via Wi-Fi | every build of the firmware (`scripts/pack_webgui.py`) |
| FLipMouse, via Wi-Fi: `main/webgui.html.gz` in [esp32_mouse_keyboard](https://github.com/asterics/esp32_mouse_keyboard) | `python3 scripts/webgui_copies.py update esp32`, then build the ESP32 firmware |
| public website: [Addon-Bluetooth-WebGUI](https://github.com/asterics/Addon-Bluetooth-WebGUI), branch `main` | `python3 scripts/webgui_copies.py update website`, then commit and push |

`python3 scripts/webgui_copies.py` shows which copies are up to date. It only changes files on the own computer and only after `update`; it
doesn't commit, push or delete anything, and never copies `secrets.txt`. The other repositories are searched next to this one.

**Version:** the general tab shows a date and a code, e.g. `2026-12-29 1a2b3c4d`. The code only depends on the content of the page, so
identical copies have the same one. It is inserted into the copies, the source itself is shown as "development version".

**For every change:** try it out with the local web server (see above), run `sh test/run.sh`, commit. The copies don't have to be updated each
time: the page asks the device for its features (`AT ID`), so different versions work together. New functions must therefore depend on a feature
(`ATDevice.hasFeature()`), and must not be shown if the device does not support them.

**For a release**, in this order:

1. Commit the web GUI, so that the version contains the right date.
2. FabiWare: build and test, publish the `.uf2` files as release on GitHub.
3. ESP32: update the copy, build and test, commit, publish the file as release: `esp32_mouse_keyboard.fm3` is the firmware for the FLipMouse 3
   (Arduino Nano RP2040 Connect), `esp32_mouse_keyboard.bin` the one for the separate module of older devices (miniBT). Don't mix them up.
4. Website: update the copy, commit, push the branch `main`. It has to be the last step: the page requires at least the firmware version
   `C.UNIFIED_GUI_MIN_FIRMWARE_VERSION` and offers the latest release of FabiWare for updating, which must already exist. Browsers can show
   the former page when it is opened for the first time afterwards, because it is cached (`serviceWorker.js`).

The web GUI offers the latest release of the ESP32 firmware for FLipMouse users, see below.

### Updating the firmware of the ESP32 (FLipMouse)

The web GUI (general tab, "Update" next to the version of the Bluetooth firmware, only via USB) writes the `.fm3` file with the boot loader in the ESP32 chip. This boot loader can't be overwritten, so
an update can be repeated in any case, even if the installed firmware crashes at the start or the updater is missing:

1. `AT BR 2` starts the boot loader and connects it directly with USB (`passThroughBTModule()` in `src/btmodule.cpp`). This ends 3 seconds after
   the program on the PC has closed the port, or after 60 seconds without data. Then the ESP32 is started normally.
2. `webgui/js_new/util/moduleFirmware.js` checks the file (project, chip, checksum, not made for the miniBT module), reads the partition table,
   writes the program to `ota_0` and finally selects it in `otadata`. Paired devices, partition table and updater are not changed. It uses
   [esptool-js](https://github.com/espressif/esptool-js) (`webgui/lib`, unmodified, Apache license). It is only loaded when it is needed and not
   packed into the devices.
3. The GUI connects again and compares the version of the module.

Meanwhile keyboard shortcuts are blocked and the browser asks before the page is closed or reloaded.

Compressed data must only be written to partitions which end at a multiple of 32 KB: the boot loader always writes complete blocks of this size.

The former way still exists: `AT UG` starts the updater in the ESP32 ([esp32_addon_bootloader](https://github.com/asterics/esp32_addon_bootloader)),
`update.py` sends the file. It deletes the installed firmware immediately, does not check for which module the file is made, and is not available
any more if the installed firmware does not work.

## Tests

`sh test/run.sh` runs all tests on a PC in less than a minute (needs `g++` and, for the tests of the GUI, `node`):

* `test/host/test_triggers.cpp`: trigger detection with simulated time
* `test/webgui/moduleupdate.test.mjs`: firmware update of the ESP32 with a simulated boot loader (`fake-esp32.mjs`)
* `test/host/test_force.cpp`: driver of the force sensor with a simulated sensor, pauses and failed transfers
* `test/host/simulator.cpp`: the firmware itself, only the hardware drivers are replaced (`test/host/stubs`). It can also be used
  manually, the commands are described at the top of the file. `KEEP_SIMULATOR=/tmp/simulator sh test/run.sh` keeps the program.
* `test/webgui/device.test.mjs`, `serial.test.mjs`: the GUI modules communicating with the simulated firmware
* `test/webgui/profiles.test.mjs`: storage of profiles, e.g. moving, renaming, full storage, interrupted changes
* `test/webgui/calibration.test.mjs`: simulated users (e.g. very weak, slow or trembling) do the setup wizard, afterwards the
  simulated firmware has to detect all of their sips and puffs using the calculated settings
* `test/webgui/actions.test.mjs`: recording of actions with keyboard, mouse and gamepad; the firmware has to know all key names of the GUI
* `test/webgui/tones.test.mjs`: tones of the buzzer for sequences and long presses (the simulator reports them after `!tones`)
* `test/webgui/wifi.test.mjs`: Wi-Fi access, web server and WebSocket of the simulated firmware, using real network connections on the PC
* `test/webgui/copies.test.mjs`: version of the web GUI, comparing and updating its copies
* `test/webgui/manuals.test.mjs`: links of the web GUI to the chapters of the user manuals (`doc/UserManual`), please adapt `helpHash` in
  `constantsGeneric.js` if a heading is changed
* `test/conditions.txt`: notation of triggers, used for testing both firmware and GUI. Add new notations here first.

These tests do not cover the hardware drivers, USB/Bluetooth output and real signal levels.

## Suggestions for further development

* **Settings as part of the source**: `AT TS`, `AT DX` etc. are still fields of `struct ProfileSettings`. If parameters were stored by the
  source (name and value), a new sensor could bring its own settings without changing `commands.cpp` and `reporting.cpp`.
* **Combinations**: inputs that are active at the same time, e.g. `press(b1+b2)`. The tree allows adding this as a new gesture.
* **Zones for analog values**: `press(pressure>700)` would make thresholds per trigger possible.
* **Presets for user groups** (e.g. tremor: longer debouncing, longer multi-press time) instead of single values.
* **Continuous integration**: run `test/run.sh` and the build of all three targets for every commit.
* **Library versions**: `lib_deps` uses version ranges and two libraries without a version; pinning them makes builds reproducible.
