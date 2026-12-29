# FabiWare protocol (version 3, firmware 4.x)

All commands are text lines sent to the serial interface (115200 baud), ending with CR and/or LF. The complete list of
commands is documented in [src/commands.h](../src/commands.h). The device only sends data if the DTR signal is active; a program that
opens the port should set it explicitly, because not every operating system or browser does so. This document describes the parts that changed with firmware version 4:
[triggers](#triggers-at-tr), [profiles](#profiles), [paired Bluetooth devices](#paired-bluetooth-devices-at-bp), [Wi-Fi access](#wi-fi-access-at-wf), [device description](#device-description-at-id), [live reports](#live-reports-at-sr--at-er)
and [learn mode](#learn-mode-at-lm).

## Triggers: AT TR

A trigger connects a user activity with an action:

```
AT TR <step> [> <step> ...] : <AT command without "AT">
```

| Example | Meaning |
|---|---|
| `AT TR press(b1) : KH KEY_A` | hold key "A" as long as button 1 is pressed |
| `AT TR press(b1,2) > press(strongsip) : CL` | double-press button 1, then strong sip: left click |
| `AT TR long(b2) > press(up) : KP KEY_PAGE_UP` | long-press button 2, then stick up |
| `AT TR press(strongsip) > press(left) : MA MX 100;CL;` | the action can be any action command, including macros |

### Steps

| Step | Meaning | Short forms |
|---|---|---|
| `press(<input>)` | input becomes active | `b1`, `tap(b1)` |
| `press(<input>,<n>)` | n presses in quick succession (2-5) | `double(b1)`, `triple(b1)` |
| `long(<input>)`, `long(<input>,<ms>)` | input is active for a long time: time of `AT LP`, or 1-30000 ms | |
| `release(<input>)` | input becomes inactive | |

The available input names are reported by [AT ID](#device-description-at-id), e.g. `b1`, `sip`, `strongpuff`, `up`.
A trigger can consist of up to 5 steps. Upper/lower case and spaces do not matter; the device always prints the canonical form
used in the table.

### Commands

| Command | Meaning |
|---|---|
| `AT TR <conditions> : <action>` | adds a trigger; replaces the action if a trigger with the same conditions exists; action `NC` removes it |
| `AT TR delete <conditions>` | removes a trigger |
| `AT TR list` | prints all triggers of the current profile |
| `AT TR clear` | removes all triggers of the current profile |
| `AT TR` (no parameter) | toggles the right mouse button, as in all former versions |

The answer is `OK` or an error: `E: invalid trigger condition`, `E: invalid action`, `E: trigger memory full`, `E: not found`.
Like all other settings, triggers are changed in memory and are stored with `AT SA <name>`.

### Which trigger is performed?

All triggers of a profile form a tree. Triggers with the same beginning share the same branch:

```
press(b1)                  -> KEY_A
 └─ press(strongsip)       -> KEY_B
press(strongsip)
 ├─ press(up)              -> KEY_PAGE_UP
 └─ press(down)            -> KEY_PAGE_DOWN
```

* If nothing can follow, the action is performed immediately, without any delay.
* If a longer trigger is possible, the action waits until it is clear that the longer one does not occur: in the example, KEY_A is
  written as soon as the sequence timeout has passed after button 1 without a strong sip.
* If the longer trigger occurs, only its action is performed.
* "Hold" actions (`KH`, `HL`, `JP`, ...) last as long as the input of the last step is active.

| Setting | Meaning | Default |
|---|---|---|
| `AT TO <ms>` | sequence timeout: maximum time between two steps | 750 |
| `AT LP <ms>` | time for a long press | 1000 |
| `AT MP <ms>` | maximum time between multiple presses | 400 |

The value 0 selects the default. These settings are the same for all profiles.

**Tones:** while a trigger is performed, the buzzer tells the user what the device is doing. `AT AS <uint>` selects the tones for all
profiles: 0 = none, 1 = trigger sequences (default), 2 = long presses, 3 = both. They also need an active buzzer (`AT AB 1` or `AT AB 2`).

| Tone | Meaning | `AT AS` |
|---|---|---|
| short, higher with every step | step of a sequence recognised, the device waits for the next one | 1, 3 |
| 300 or 400 Hz | the sequence is complete, its action is performed | 1, 3 |
| two low tones | sequence not continued in time (or by another input), no action is performed | 1, 3 |
| 1175, 1397, 1760, 2093 Hz | an input is held and its first, second, ... long press time has passed | 2, 3 |

The tones for long presses help to release an input at the right time, e.g. if `long(b1)` and `long(b1,3000)` are used. Only times which are used by
the triggers of this input are indicated. If a step or the end of a sequence is recognised at the same moment, only the tone of the sequence is played (`AT AS 3`).

There are no low tones if the action of a shorter trigger is performed instead. The tones of strong sip and puff and
of profile changes are independent of this setting.

**Stick directions:** `up`, `down`, `left` and `right` are always available as the first step if the stick is in "alternative actions"
mode (`AT MM 0`). In the other modes the stick moves the cursor (or joystick), and a direction is only detected as the continuation
of a trigger that has already started, e.g. `press(strongsip) > press(up)`. The cursor does not move while the device waits for it.

### Migration of AT BM

`AT BM <number>` is not needed any more. Profiles and settings files of former versions can still be loaded: the firmware and the web
GUI convert the button numbers to triggers. The profile is stored in the new format when it is saved for the next time.
`<n>` is the number of physical buttons (FABI: 5, FLipMouse: 3).

| Former number | Trigger |
|---|---|
| 1 ... n | `press(b1)` ... |
| n+1 ... n+4 | `press(up)`, `press(down)`, `press(left)`, `press(right)` |
| n+5, n+6 | `press(sip)`, `press(puff)`; with a FABI joystick module: `press(bl)`, `press(br)` |
| n+7, n+8 | `press(strongsip)`, `press(strongpuff)` |
| n+9 ... n+12 | `press(strongsip) > ` up, down, left, right |
| n+13 ... n+16 | `press(strongpuff) > ` up, down, left, right |

## Mounting position of the stick: AT RO, AT FX, AT FY

If the device is not mounted upright, the directions of the stick can be adapted. The settings belong to the profile.

| Command | Meaning |
|---|---|
| `AT RO <angle>` | rotates the directions: 0, 90, 180 or 270 degrees |
| `AT FX <0/1>` | 1: swaps left and right |
| `AT FY <0/1>` | 1: swaps up and down |

The rotation is applied first, so `AT FX 1` always swaps what the user sees as left and right. This affects the mouse cursor, the
joystick, the inputs `up`, `down`, `left`, `right` and the values in the live reports. The web GUI only shows the buttons for flipping
if `AT ID` contains `FX` and `FY` in the `params` of the stick.

## Profiles

A profile (called "slot" in former versions) contains all settings and triggers. The device stores up to 10 profiles. They are
numbered from 0 in the order in which `AT NE` activates them.

| Command | Meaning |
|---|---|
| `AT SA <name>` | saves the current settings: overwrites the profile with this name, or adds a new one at the end |
| `AT LO <name>` | activates a profile; without a name: the next one |
| `AT NE` | activates the next profile; after the last one follows the first one |
| `AT LI` | prints numbers and names: `Profile0:mouse` |
| `AT LA` | prints all profiles as they are stored: a line `Profile:<name>`, followed by AT commands. The last line is `END` |
| `AT MV <from> <to>` | moves a profile to another position: after `AT MV 2 0` the third profile is the first one |
| `AT RN <number> <name>` | renames a profile. Actions of all profiles which load it (`AT LO`, also in macros) are adapted |
| `AT DE <name>` | deletes a profile. If it was active, the next one becomes active (or the last one). Without a name: deletes all profiles |

Names have 1 to 40 characters (UTF-8) without control characters and without spaces at the beginning or end. Special characters like
`.!-&+*: ()` are possible, but `;` and `\` need a backslash in macros (`AT MA`), therefore the GUI does not accept them (and also not
`//`, which separates languages). Each name can only be used once. The active profile stays
active when profiles are moved or renamed, and voice messages are moved together with their profile.

`SA`, `LO`, `MV`, `RN` and `DE` answer `OK` or an error, in which case nothing was changed:

| Answer | Meaning |
|---|---|
| `E: not found` | there is no profile with this name or number |
| `E: name already exists` | another profile has this name |
| `E: invalid name` | empty, too long, control characters, or spaces at the beginning or end |
| `E: storage full` | 10 profiles are stored, or the flash memory is full |

A profile that was stored by a former version contains `AT BM` commands until it is saved again.

## Paired Bluetooth devices: AT BP, AT BN, AT BA, AT BJ

Only for devices with the feature `bt-pairings`: FABI, and the FLipMouse if its Bluetooth module (ESP32) has version 0.5.0 or higher of the firmware
[esp32_mouse_keyboard](https://github.com/asterics/esp32_mouse_keyboard). The differences of the FLipMouse are described below.

| Command | Meaning |
|---|---|
| `AT BP list` | prints all paired computers, phones etc. |
| `AT BP pair` | pairing mode: disconnects the current device and refuses all known devices until a new one was paired, but not longer than 2 minutes |
| `AT BP pair stop` | ends the pairing mode |
| `AT BP log` | prints the last Bluetooth events for troubleshooting (time in milliseconds, event, value), followed by `OK` |
| `AT BP remove <address>` | removes a pairing. The pairing also has to be removed on the other side before pairing again |
| `AT BP prefer <address>` | makes this device the preferred one, there can only be one |
| `AT BP block <address>` | the device can't connect any more, not even after pairing again |
| `AT BP allow <address>` | normal device, neither preferred nor blocked |

The answer of `AT BP list` is one line containing a JSON object, all other commands answer `OK` or `E: <reason>`:

```json
{"devices":[{"address":"0-A1B2C3D4E5F6", "name":"Office PC", "rule":"allow", "connected":true, "stored":true}], "max":16, "pairing":false, "oldKey":""}
```

`rule` is `allow`, `prefer` or `block`. The address consists of its type (0 = public, 1 = random) and 12 hex digits; it does not change, even if
the device uses random addresses. The name is empty until it was received for the first time (about 3 seconds after connecting).
If `max` is exceeded, the oldest pairing is replaced. `pairing` is `true` in pairing mode.
`stored` is `false` for a connected device whose pairing could not be stored, it disappears from the list when it disconnects. `oldKey` is the
address of a device which has tried to connect with the key of a pairing that doesn't exist here any more (during the last 30 seconds).

Connections are always established by the computer or phone, and only one is possible at a time. Therefore FABI can only refuse a device by
closing its connection as soon as it was identified:

* a blocked device is always refused
* if there is a preferred device, all other paired devices are refused for 10 seconds after the start and after the end of a connection. Refused
  attempts do not extend this time. Pairing a new device is always possible
* `AT BP prefer` also disconnects another device which is currently connected, so it can be used as an action for switching between two devices

* a removed device still has its key and tries to connect again, therefore it is refused. It is not accepted again until it has not tried to
  connect for 5 seconds, that is after it was removed on the other side, too
* pairings are kept after a firmware update: the Bluetooth library stores them in the program memory, therefore a copy is kept in the file system
  and restored at the next start. The first update to this version still erases them. In this case (`oldKey` in the list), a device can pair
  again after the pairing was removed there, too
* new devices can be paired at any time if no other device is connected. Known devices usually reconnect within less than a second,
  use `AT BP pair` to keep them away

The rules are valid for all profiles.

### Activating a device

These commands select the device which receives mouse, keyboard and joystick actions. They are intended as actions of a trigger, e.g.
`AT TR press(b1) : BN`. Only for devices with the feature `bt-select`.

| Command | Meaning |
|---|---|
| `AT BN` | activates the next device in the order of `AT BP list` |
| `AT BA <name>` | activates the device with this name (exactly as in `AT BP list`). The address can be used instead, e.g. if several devices have the same name |

The activated device becomes the preferred one, like with `AT BP prefer`. The setting is stored, therefore it is also valid after switching off.
Blocked devices are never activated. The answer is `OK` or `E: <reason>`: `not found`, `blocked`, `storage full`, and `not connected` for the FLipMouse.

* FABI: all paired devices can be activated. The current device is disconnected, then the activated one has 10 seconds to connect before others are
  accepted again. It is not known in advance if it is reachable; if it isn't, use the command again
* FLipMouse: only connected devices can be activated, the others stay connected but don't receive actions any more. If all of them receive the
  actions (no preferred device), `AT BN` starts with the first one. The FLipMouse requests the list from the Bluetooth module and sends
  `$BP prefer`, therefore version 0.5.0 of the module is sufficient

### Joystick via Bluetooth

Only for devices with the feature `bt-joystick`. Mouse and keyboard are always available via Bluetooth, the joystick is switched off by default,
because iPhones and iPads can have problems with Bluetooth devices which contain a joystick. The joystick via USB does not depend on this setting.

| Command | Meaning |
|---|---|
| `AT BJ on`, `AT BJ off` | switches the joystick via Bluetooth on or off, the setting is stored for all profiles. The answer is `OK` or `E: <reason>` |
| `AT BJ state` | prints `{"joystick":true, "applied":true}`. `applied` is `false` if the setting was changed, but is not used yet |

Computers and phones read the description of the device only while pairing. After a change, the pairing has to be removed on both sides, then they
can be paired again.

* FABI: the setting is used immediately, the current connection is closed
* FLipMouse: the setting is sent to the Bluetooth module (`$JP1`, `$JP0`), which is restarted afterwards. This interrupts all connections for some
  seconds. While Wi-Fi is active, the restart is delayed until it is switched off

The actions of the joystick have the same meaning via USB and Bluetooth: `AT J0` to `AT J5` are the axes X, Y, Z, Rx, Ry, Rz (0 to 1023). `AT JH` sets
the hat to an angle: 0 or 360 is up, 90 right, 180 down, 270 left, with steps of 45 degrees; -1 is the rest position.

### Differences of the FLipMouse

The Bluetooth module performs these commands. Up to 3 devices can be connected at the same time:

* without a preferred device, mouse and keyboard actions are sent to all connected devices. While the preferred device is connected, they are only
  sent to this one. The other devices are neither refused nor disconnected
* in the answer of `AT BP list`, every device also contains `active`: `true` if it currently receives mouse and keyboard actions
* new devices can be paired as long as less than 3 devices are connected. `AT BP pair` disconnects the oldest one if there is no free connection
* pressing button 1 for about 4 seconds removes all pairings (but not if it was already pressed while switching on, see `AT WF`)
* additional errors: `E: Bluetooth module is not ready` (e.g. shortly after switching on), `E: firmware of the Bluetooth module is too old`,
  `E: no answer of the Bluetooth module`

## Wi-Fi access: AT WF

Only for devices with the feature `wifi` (FABI, and FLipMouse with version 0.5.0 or higher of its Bluetooth module). The device opens its own Wi-Fi network (access point) and hosts the web GUI, so that a tablet,
phone or computer can be used for the configuration without cable, app or internet connection:

1. Keep button 1 pressed while switching on the device, until two rising tones are played. (Or use the web GUI, or an input with the action `AT WF`)
2. Connect with the network `FABI-XXXX` (FLipMouse: Bluetooth name and 4 digits). The web GUI opens automatically, otherwise open `http://10.1.1.1`.
   (Phones: switch off mobile data for that, otherwise the browser does not use the Wi-Fi without internet access)

| Command | Meaning |
|---|---|
| `AT WF` | starts or stops the access point, e.g. as action of a button |
| `AT WF on`, `AT WF off` | starts or stops the access point |
| `AT WF state` | prints state, network name and address |
| `AT WF log` | prints the last network requests (time in milliseconds, request, answer) for troubleshooting, followed by `OK` |

The answer of `AT WF state` is one line containing a JSON object, all other commands answer `OK` or `E: <reason>`:

```json
{"wifi":true, "name":"FABI-ABCD", "address":"http://10.1.1.1", "connected":false, "timeout":540}
```

The web GUI sends `AT WF off` if the user presses the disconnect button while it is connected via Wi-Fi. `OK` is sent before the connection ends.

`connected` is `true` if a web GUI is connected via Wi-Fi. `timeout` is the time in seconds until the access point is stopped automatically: this
happens after 10 minutes without a connected web GUI. After a restart, the access point is only active if button 1 is pressed.

**The network has no password:** while it is active, everybody nearby can connect and change the settings, including the keys which are sent to
the computer. Therefore it should only be switched on when it is needed.

**Only one device can be connected:** other phones or computers are refused until this one has left the network, so that several users can't
change the settings at the same time.

### Commands via WebSocket

`ws://10.1.1.1/ws` accepts the same text lines as the serial interface. The device sends binary messages containing UTF-8 text; a message
can contain several lines or parts of them, and even a character can be split up. Rules:

* Answers are only sent to the connection which has sent the command. Live reports (`AT SR`, `AT ER`) are switched on and off for each connection
* Only one connection is possible. A new one replaces the former one, which is closed with the code 4000
* Connections from web pages of other servers are refused (headers `Origin` and `Host`)

If WebSockets are not available, normal requests can be used: the answer of `GET /stream?<id>` never ends and contains everything the device sends,
`POST /send?<id>` transfers commands. `<id>` is chosen by the client (up to 16 characters). The stream is closed if there was no `POST` for
12 seconds (it can be empty). The character `0x04` is sent before closing if the stream was replaced by a new connection.

## Device description: AT ID

The answer is one line containing a JSON object (shortened and wrapped here):

```json
{"device":"FABI", "version":"v4.0.0", "protocol":3, "board":"...", "vid":"0x2E8A", "pid":"0xF10F", "ready":true,
 "storage":{"total":1048576,"used":355},
 "profiles":{"max":10,"maxNameLength":40},
 "features":["usb","ir","buzzer","longpress-tones","bt","bt-pairings","bt-select","bt-joystick","wifi","audio"],
 "trigger":{"maxSteps":5,"maxTriggers":48,"maxCount":5,"bmButtons":5,"gestures":["press","long","release"]},
 "sources":[
  {"id":"pressure", "type":"pressure", "label":"Sip and puff // Saug-Puste-Steuerung", "hw":"DPS310",
   "inputs":[{"id":"sip","label":"Sip // Ansaugen"}, {"id":"strongsip","label":"Strong sip // Starkes Ansaugen","supersedes":"sip"}],
   "channels":[{"id":"p","label":"Pressure // Druck","min":0,"max":1023}],
   "params":[{"cmd":"TS","label":"Sip threshold // Schwellenwert Saugen","min":0,"max":512}]}
 ]}
```

| Property | Meaning |
|---|---|
| `ready` | `false`: the detection of the sensors (FLipMouse: and of the Bluetooth module) is not finished, ask again after a short time |
| `profiles` | maximum number of profiles, maximum number of characters of a name (missing in former versions: 13 bytes) |
| `features` | optional functions of the device; the GUI only shows matching settings |
| `trigger` | limits of `AT TR`; `bmButtons` is the number of physical buttons used for converting `AT BM` |
| `sources` | detected sensors, only these are listed |
| `sources[].type` | `buttons`, `stick` and `pressure` have special views in the GUI, all others get a generic view |
| `inputs` | what can be used in triggers. `supersedes`: this input always passes the other one first |
| `channels` | analog values, reported in the same order in live reports |
| `params` | settings of the sensor: `AT <cmd> <value>` |

All labels have the form `english // german`.

## Live reports: AT SR / AT ER

`AT SR` starts, `AT ER` stops the reports. There are two kinds of lines, each with one JSON object:

```
LIVE {"t":11240,"profile":1,"in":["b1"],"v":{"pressure":[512],"stick":[0,0]}}
EVENT {"t":11370,"in":"b1","s":0}
EVENT {"t":11770,"tr":"press(b1)"}
```

* `LIVE` is the current state. It is sent when something changes, at most every 50 ms, and at least every 500 ms (so that a lost connection
  can be detected). `t`: device time in ms, `profile`: index of the current profile, `in`: active inputs, `v`: values of all channels by source.
  Optional: `learn` (learn mode is active), `bat` (battery level in percent).
* `EVENT` is sent immediately: an input became active (`"s":1`) or inactive (`"s":0`), or a trigger (`tr`) was performed.

## Learn mode: AT LM

`AT LM <seconds>` (up to 60): inputs are reported as `EVENT`, but no actions are performed and the stick does not move the cursor.
This is how the GUI finds out which activity a user wants to use. The mode ends automatically, so that a user who depends on the
device can not lose control of the computer; the GUI renews it as long as the dialog is open. `AT LM 0` ends it immediately.
