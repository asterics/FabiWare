<p align="center"><img src="images/logo_fabi.svg" alt="FABI logo" width="45%"></p>

# FABI – User Manual

<p align="center"><b>Flexible Assistive Button Interface</b><br>for firmware version 4.0 · December 2026</p>

<p align="center"><img src="images/photos/fabi_with_buttons.jpg" alt="FABI with two connected buttons" width="80%"></p>

## Contents

<!-- toc -->

- [Introduction](#introduction)
  - [New in version 4](#new-in-version-4)
- [Safety instructions](#safety-instructions)
- [The device](#the-device)
  - [Light and tones](#light-and-tones)
- [Getting started](#getting-started)
  - [1. Connecting buttons](#1-connecting-buttons)
  - [2. Connecting to a computer or tablet](#2-connecting-to-a-computer-or-tablet)
  - [3. Adapting the settings](#3-adapting-the-settings)
- [The configuration manager](#the-configuration-manager)
  - [Opening it via USB](#opening-it-via-usb)
  - [Opening it via Wi-Fi](#opening-it-via-wi-fi)
  - [Title bar and tabs](#title-bar-and-tabs)
  - [Setup wizard](#setup-wizard)
- [Tab Actions](#tab-actions)
  - [Adding an action](#adding-an-action)
  - [Which action is performed?](#which-action-is-performed)
  - [Mouse actions](#mouse-actions)
  - [Keyboard actions](#keyboard-actions)
  - [Joystick actions](#joystick-actions)
  - [Device actions](#device-actions)
  - [Infrared actions](#infrared-actions)
  - [Macros](#macros)
- [Tab Profiles](#tab-profiles)
  - [Voice messages](#voice-messages)
  - [Backups and demo profiles](#backups-and-demo-profiles)
  - [Profile test mode](#profile-test-mode)
- [Tab Timings](#tab-timings)
- [Tab General](#tab-general)
  - [Global settings](#global-settings)
  - [Bluetooth devices](#bluetooth-devices)
  - [Joystick via Bluetooth](#joystick-via-bluetooth)
  - [Wi-Fi access](#wi-fi-access)
  - [Device features and updates](#device-features-and-updates)
- [Tab Visualization](#tab-visualization)
- [Optional sensors](#optional-sensors)
  - [Sip and puff (tab Sip and Puff)](#sip-and-puff-tab-sip-and-puff)
  - [Stick (tab Stick-Config)](#stick-tab-stick-config)
- [Using Bluetooth](#using-bluetooth)
  - [Pairing a new device](#pairing-a-new-device)
  - [Switching between devices](#switching-between-devices)
  - [Phones and tablets](#phones-and-tablets)
- [Troubleshooting](#troubleshooting)
- [Appendix](#appendix)
  - [Macro commands](#macro-commands)
  - [Key names](#key-names)
  - [Further links](#further-links)
- [Contact](#contact)
  - [Disclaimer](#disclaimer)
  - [Acknowledgements](#acknowledgements)

<!-- /toc -->

## Introduction

FABI – the "Flexible Assistive Button Interface" – connects up to five momentary switches (buttons) to a computer, tablet or smartphone and performs mouse, keyboard and joystick actions with them. People with limited motor capabilities can play computer games, surf the internet, write e-mails and much more. Commercially available switches, inexpensive arcade buttons or homemade electrical contacts can be used.

FABI behaves like an ordinary mouse, keyboard and joystick. It works with Windows, macOS, Linux, Android, iOS and iPadOS, and no additional software has to be installed. All settings are made with the **configuration manager**, a web page which you open in your browser. The settings are stored in the device, so it can be used with any computer afterwards.

FABI is available as an open source construction kit, including [building instructions](https://github.com/asterics/FABI). The first version was developed in the *AsTeRICS Academy* project at the UAS Technikum Wien. In 2017, the non-profit [AsTeRICS Foundation](https://www.asterics-foundation.org) was founded in order to foster open source assistive technology and to make it available at low cost. All software modules, hardware design files and documents can be used and modified free of charge.

### New in version 4

- **Profiles** are the new name of the former "slots". They can have longer names (up to 40 characters), and they can be renamed and moved.
- **Combinations:** actions can be triggered by pressing once, several times or long, by releasing, and by several inputs one after the other, e.g. "Button 1, then button 2".
- **Learning by doing:** show the device which input you want to use, and show the computer which action should be performed.
- The **setup wizard** measures what is comfortable for you and calculates suitable settings.
- **Wi-Fi access:** the configuration manager can be opened on a tablet or phone, without cable, app or internet connection.
- **Bluetooth devices** can be managed: preferred and blocked devices, and actions for switching between them.
- **Tones** guide you through combinations and long presses.

Settings files of former versions can still be used, they are converted automatically.

## Safety instructions

> **Attention:** Please read these instructions carefully before using FABI. Improper use might cause harm and injuries for which the AsTeRICS Foundation cannot be held responsible!

- Attach only appropriate buttons to this device. In case of doubt, consult an expert.
- Do not use the device in combination with safety critical devices or medical devices.
- Use the device only with non-critical consumer electronics.
- Do not use the device in an explosive environment (e.g. oxygen).

## The device

<p align="center"><img src="images/photos/fabi.jpg" alt="FABI with display and coloured light" width="60%"><br><em>Figure 1: FABI with display and coloured light</em></p>

| Part | Purpose |
|---|---|
| 5 sockets (3.5 mm jacks) | connection of buttons. If you don't know which socket belongs to which number, press the buttons and watch the tab [Visualization](#tab-visualization) |
| USB socket (micro USB) | power supply, charging the battery and connection to the computer |
| On/off switch | on the side of the device |
| Coloured light | shows the active profile |
| Display | shows the active profile, the battery and the connection: `USB` or `BT` (Bluetooth) |
| Loudspeaker | tones and [voice messages](#voice-messages) |
| Infrared receiver and transmitter | record commands of remote controls and send them, e.g. to a TV set |
| Socket for sensors | optional sensors: [sip and puff, or a stick](#optional-sensors) |

This table describes the current construction kit (FABI 3 with Raspberry Pi Pico W or Pico 2 W). Depending on version and equipment, some parts may be missing. The configuration manager only shows the functions which are available on your device.

**Battery:** Devices with a battery (only with Raspberry Pi Pico 2 W) can be used without a cable. After 3 minutes without any activity they go to sleep in order to save energy. Press a button to wake them up. They don't go to sleep while they are connected to a computer via USB or while Wi-Fi is switched on.

### Light and tones

| Signal | Meaning |
|---|---|
| Light has a constant colour | colour of the active profile, it can be chosen in the tab [Profiles](#tab-profiles) |
| Light pulses slowly | the active profile uses Bluetooth, but no device is connected |
| Light blinks white | the stick is being calibrated, please don't touch it |
| Three rising tones | the device was switched on |
| One tone, or several equal tones | another profile was activated. The height (and number) of the tones shows which one |
| Low tone | calibration was started |
| Two rising tones / two falling tones | Wi-Fi access was switched on / off |

You can choose in the tab [General](#tab-general) which tones are used.

<!-- same page -->
## Getting started

### 1. Connecting buttons

Plug one or more buttons into the sockets. All momentary switches with a 3.5 mm jack plug are suitable.

<p align="center"><img src="images/photos/fabi_2_buttons.jpg" alt="FABI with two buttons" width="52%"><br><em>Figure 2: FABI with two buttons</em></p>

### 2. Connecting to a computer or tablet

**USB cable:** Connect FABI to the computer with a micro USB cable (data cable, not only a charging cable). Then switch it on. Be careful with the plug, strong forces can damage the socket.

**Android devices with USB:** Many phones and tablets support "USB OTG" (on the go). Use a suitable adapter between the USB cable and the phone. A mouse cursor appears as soon as FABI is used.

<p align="center"><img src="images/photos/usb_otg.jpg" alt="Connection to a phone or tablet with an OTG adapter (here: FLipMouse, FABI is connected in the same way)" width="58%"><br><em>Figure 3: Connection to a phone or tablet with an OTG adapter (here: FLipMouse, FABI is connected in the same way)</em></p>

**Bluetooth:** No cable to the computer, phone or tablet is necessary. FABI is supplied by its battery, a USB charger or a power bank. See [Using Bluetooth](#using-bluetooth).

### 3. Adapting the settings

1. Open the [configuration manager](#the-configuration-manager).
2. Assign actions to your buttons in the tab [Actions](#tab-actions), or start with one of the [demo profiles](#backups-and-demo-profiles).
3. If pressing is difficult, adapt the times in the tab [Timings](#tab-timings).
4. If needed, create further [profiles](#tab-profiles), e.g. one for the computer and another one for the tablet.

<!-- same page -->
## The configuration manager

The configuration manager is a web page. There are two ways of opening it: on a computer via USB cable, or on any device via Wi-Fi.

### Opening it via USB

You need a computer with Windows, macOS or Linux and one of the browsers **Chrome, Chromium or Edge**. Other browsers may not be able to connect to USB devices.

1. Connect FABI to the computer with the USB cable.
2. Open **[fabi.asterics.eu](https://fabi.asterics.eu)** in the browser.
3. Click **Connect to FABI via USB**.
4. Select the entry of your device in the list, e.g. "COM4", and confirm it with **Connect**. The list only shows suitable devices. If it is empty, see [Troubleshooting](#troubleshooting).

<p align="center"><img src="images/fabi/en/start.png" alt="Start page of the configuration manager" width="55%"><br><em>Figure 4: Start page of the configuration manager</em></p>

**Use Test mode without real FABI** opens the configuration manager with a simulated device. This is useful for having a look at all functions.

### Opening it via Wi-Fi

This also works on tablets and phones, with all common browsers. FABI creates its own Wi-Fi network for this purpose, an internet connection is not needed.

1. **Switch on Wi-Fi:** keep button 1 pressed while switching on FABI, until two rising tones are played. Alternatively, use the button in the tab [General](#wi-fi-access) or an [action](#device-actions).
2. **Connect** the tablet, phone or computer with the Wi-Fi network `FABI-XXXX` (XXXX are 4 characters which are different for each device). There is no password. On phones, switch off mobile data before.
3. The configuration manager **opens automatically** after some seconds. If it doesn't, open the address `http://10.1.1.1` in a browser. If the phone warns you that there is no internet connection, stay connected.
4. **When you are finished**, press the disconnect button at the top right (see below) and confirm the question. This switches off the Wi-Fi of FABI.

<p align="center"><img src="images/fabi/en/phone_actions.png" alt="Configuration manager on a phone. The tabs can be found in the menu" width="27%"> <img src="images/fabi/en/phone_menu.png" alt="Configuration manager on a phone. The tabs can be found in the menu" width="27%"><br><em>Figure 5: Configuration manager on a phone. The tabs can be found in the menu</em></p>

> **Attention:** The network has no password. While it is active, everybody nearby can connect and change the settings. Therefore only switch it on when you need it. Only one device can be connected at a time. If nobody uses the configuration manager for 10 minutes, Wi-Fi is switched off automatically.

These functions are only available via USB or need an internet connection: updating the firmware, creating voice messages, demo profiles and this manual.

### Title bar and tabs

<p align="center"><img src="images/fabi/en/titlebar.png" alt="Title bar and tabs" width="100%"><br><em>Figure 6: Title bar and tabs</em></p>

- **Active profile:** shows which profile is active, and allows to select another one. The settings of the tabs belong to this profile, unless it says "valid for all profiles". The coloured square shows the colour of the profile, a Bluetooth symbol appears if it uses Bluetooth.
- **Connection state** with the **disconnect button** on the right.
- **Tabs:** only the tabs which are suitable for your device are shown.
- Small buttons with a **question mark** explain individual settings.

**Changes are applied and stored immediately.** There is no button for saving, except in dialogs and in the [profile test mode](#profile-test-mode). The settings are kept if the device is switched off.

### Setup wizard

The wizard measures what is comfortable for you and suggests suitable settings. Start it with **Setup wizard: find suitable settings** in the tabs Timings, Sip and Puff or Stick-Config (the last two are only visible if the sensors are connected).

1. Select what you want to set up, and click **Start**.
2. Follow the instructions: e.g. press a button as you normally do, press it twice. Each step is repeated several times, the circles show how often. If a step is not possible, use **Skip this step**. If there is no input, the wizard continues automatically.
3. The result shows the former and the new values. They are **already active, so you can try them**. If you don't save them within one minute, the former values are restored.
4. **Save** keeps the new settings, on request also for all other profiles. **Measure again** starts from the beginning.

<p align="center"><img src="images/fabi/en/wizard_step.png" alt="A step of the wizard: two of three inputs were recognised" width="58%"><br><em>Figure 7: A step of the wizard: two of three inputs were recognised</em></p>

<p align="center"><img src="images/fabi/en/wizard_result.png" alt="Result: former and new settings" width="64%"><br><em>Figure 8: Result: former and new settings</em></p>

While measuring, the device performs no actions.

## Tab Actions

This tab shows what the device does: on the left the input ("when …"), on the right the action.

<p align="center"><img src="images/fabi/en/actions.png" alt="Tab Actions: list of all actions of the profile" width="90%"><br><em>Figure 9: Tab Actions: list of all actions of the profile</em></p>

- Click an entry to change it. The dustbin deletes it.
- **Not used yet** shows inputs without an action. Click one of them to assign an action to it.
- A clock with an explanation means that an action is performed with a short delay. The reason is another action which starts with the same input, see [Which action is performed?](#which-action-is-performed)
- **All profiles** shows the actions of all profiles below each other.
- An entry lights up when its action is performed.

### Adding an action

Click **Add Action**. The dialog has two parts: **1. When …** and **2. … do this**.

**1. When …** – The dialog waits for your input. Simply do it on the device: press a button, press it twice, hold it, or use several inputs one after the other. Meanwhile, the device performs no actions.

<p align="center"><img src="images/fabi/en/action_detect.png" alt="Part 1: show the device which input you want to use" width="70%"><br><em>Figure 10: Part 1: show the device which input you want to use</em></p>

If you prefer to select the input, click **Stop Auto-Learn mode**. Then you can choose the input and how it is used:

| Kind of input | Meaning |
|---|---|
| press | the input is used once |
| press twice, … press 5 times | several times in quick succession |
| press long | the input is held. The time is set in the tab [Timings](#tab-timings), or individually for this action |
| release | the input ends |

With **Then another input (combination)** you can add further steps, up to 5.

<p align="center"><img src="images/fabi/en/action_when.png" alt="A combination of two inputs" width="70%"><br><em>Figure 11: A combination of two inputs</em></p>

**2. … do this** – There are two ways of choosing the action:

- **Learn action:** do it with keyboard, mouse or gamepad, e.g. press the key which FABI should press later on, or type a text. Hold the key longer if it should be held as long as the input.
- **Select an action** from the list. The buttons above it limit the list to one category.

<p align="center"><img src="images/fabi/en/action_keyboard.png" alt="Part 2: action &quot;Press key(s)&quot; with the keys Ctrl and C" width="70%"><br><em>Figure 12: Part 2: action "Press key(s)" with the keys Ctrl and C</em></p>

**Save** stores the action in the current profile, **Save for all profiles** in all of them. A profile can contain up to 48 actions.

### Which action is performed?

- If no other action starts with the same input, the action is performed immediately.
- If there is also a combination, the device waits a short time to find out whether the combination is continued. Only then is the action for the single input performed. If the combination is completed, only its action is performed.
- If there is also an action for a long press, the action for the short press is performed when the button is released.
- "Hold" actions last as long as the last input is active, e.g. as long as you press the button.

> **Tip:** If delays disturb you, use different buttons instead of combinations, or reduce the times in the tab [Timings](#tab-timings).

### Mouse actions

| Action | Explanation |
|---|---|
| Hold left / right / middle mouse button | pressed as long as the input, e.g. for dragging objects |
| Click left / right / middle mouse button | short click |
| Double click left mouse button | |
| Press or release mouse button (toggle) | changes the state each time: pressed – released. Useful for dragging without holding |
| Scroll up / down | turns the mouse wheel |
| Move mouse horizontally (x-axis) | the number is the speed: positive values move right, negative values left |
| Move mouse vertically (y-axis) | positive values move down, negative values up |

Moving becomes faster while the input is held, and stops when it ends.

### Keyboard actions

| Action | Explanation |
|---|---|
| Hold key(s) | pressed as long as the input, e.g. for games |
| Press key(s) + release automatically | pressed shortly, e.g. for shortcuts like Ctrl+C |
| Press or release key(s) (toggle) | changes the state each time |
| Write word | writes a text |

Several keys can be combined. All key names can be found in the [appendix](#key-names). Please choose the keyboard layout of your computer in the tab [General](#tab-general), otherwise wrong characters can appear.

### Joystick actions

FABI behaves like a gamepad with 3 sticks (6 axes), buttons and a hat switch.

| Action | Explanation |
|---|---|
| Joystick 1 / 2 / 3 set x-axis or y-axis | value from 0 to 1023, the middle position is 512 |
| Hold joystick button | number of the button, pressed as long as the input |
| Set joystick hat position | angle: 0 = up, 90 = right, 180 = down, 270 = left, also values in between in steps of 45. -1 = middle position |

Games and programs have to support joysticks. In Windows, you can test them with the program `joy.cpl`. For using the joystick via Bluetooth, it has to be [switched on](#joystick-via-bluetooth) first.

### Device actions

| Action | Explanation |
|---|---|
| Load next profile | activates the next [profile](#tab-profiles), after the last one follows the first one |
| Load profile by name | activates a certain profile |
| Activate next Bluetooth device | switches between [Bluetooth devices](#bluetooth-devices), e.g. from the computer to the tablet |
| Activate Bluetooth device by name | activates a certain Bluetooth device |
| Wi-Fi configuration access on/off | see [Opening it via Wi-Fi](#opening-it-via-wi-fi) |
| Calibrate stick middle position | only useful with a stick, see [Optional sensors](#optional-sensors) |
| No command (empty) | |

### Infrared actions

FABI can learn commands of infrared remote controls and send them, e.g. to a TV set.

<p align="center"><img src="images/fabi/en/action_infrared.png" alt="Recording and selecting infrared commands" width="66%"><br><em>Figure 13: Recording and selecting infrared commands</em></p>

1. Choose the category **Infrared** and open **Record or delete IR commands**.
2. Enter a name, e.g. "louder", and click **Record**.
3. Point the remote control at the infrared receiver of FABI and press the desired key.
4. Select the new command as action. **Play infrared command** sends it once, **Hold infrared command** as long as the input lasts.

The commands are available in all profiles.

### Macros

A macro performs several commands one after the other. Choose the category **Macro**, and add commands with the list or write them, separated by semicolons. The input help shows if every command is correct. All commands are listed in the [appendix](#macro-commands).

<p align="center"><img src="images/fabi/en/action_macro.png" alt="A macro: click, wait half a second, write &quot;Hello!&quot; and press Enter" width="66%"><br><em>Figure 14: A macro: click, wait half a second, write "Hello!" and press Enter</em></p>

<!-- same page -->
## Tab Profiles

A profile contains all actions and most settings, e.g. "Mouse", "Keyboard" and "Tablet". Up to 10 profiles can be stored in the device. You can switch between them during use, with the actions *Load next profile* and *Load profile by name*. After switching on, the first profile is active.

<p align="center"><img src="images/fabi/en/profiles.png" alt="List of profiles, and creating a voice message" width="90%"><br><em>Figure 15: List of profiles, and creating a voice message</em></p>

- **Name:** click a name to activate the profile.
- **Color:** the light of FABI has this colour while the profile is active.
- **Connection:** the arrow button switches between **USB** and **BT** (Bluetooth). It determines where mouse and keyboard actions are sent to.
- **Actions:** the arrow moves a profile up, the pencil renames it, the dustbin deletes it. The device activates the profiles in the order of the list.

**Add new profile:** enter a name and click **Create Profile**. The active profile is duplicated, so you can change the copy afterwards. Names can have up to 40 characters.

### Voice messages

FABI can say a sentence when a profile is activated, e.g. its name.

1. Activate the profile and enter the message.
2. Choose language and voice, and click **Generate**.

The messages are generated by the online service *ResponsiveVoice*. An API key of this service is necessary, use the link **Get an API key**. The key is only stored in your browser. The messages are stored in FABI, so no internet connection is needed for using them. The volume can be changed in the tab [General](#tab-general).

### Backups and demo profiles

<p align="center"><img src="images/fabi/en/profiles_backup.png" alt="Backups and demo profiles" width="85%"><br><em>Figure 16: Backups and demo profiles</em></p>

**Download backup** stores all profiles in a file on your computer (ending: `.set`). The browser puts it into its download folder. Move it to another folder, so that you will find it again.

**Select file** reads such a file. Then there are two possibilities:

- **Upload and replace all Profiles:** all profiles of the device are deleted and replaced.
- **Show advanced options:** choose single profiles which are added to the existing ones.

Backups are also useful for copying the settings to another device, or for keeping settings for different users.

**Demo profiles** are examples which show what is possible. Select one of them to see its description. **Apply demo profiles** replaces all profiles of the device, so please make a backup before.

### Profile test mode

This mode is useful if you use the configuration manager with FABI itself: an unsuitable setting could make it impossible to correct it again. In the test mode, changes are not applied immediately.

<p align="center"><img src="images/fabi/en/testmode.png" alt="Settings of the profile test mode" width="80%"><br><em>Figure 17: Settings of the profile test mode</em></p>

<p align="center"><img src="images/fabi/en/testmode_bar.png" alt="Bar at the bottom of the page while the test mode is active" width="90%"><br><em>Figure 18: Bar at the bottom of the page while the test mode is active</em></p>

1. Switch on **Enable profile test mode**. A bar appears at the bottom of the page.
2. Change the settings.
3. Click **Test current profile**. The test starts after a countdown, so you can change to another program, e.g. a game.
4. When the test duration is over, the former settings are active again. If you were satisfied, click **Save current profile**. Otherwise change the settings again or click **Revert profile changes**.

Countdown and test duration can be changed (10 and 90 seconds by default).

<!-- same page -->
## Tab Timings

These times are valid for all profiles. The [setup wizard](#setup-wizard) can find suitable values.

<p align="center"><img src="images/fabi/en/timings.png" alt="Tab Timings" width="90%"><br><em>Figure 19: Tab Timings</em></p>

| Setting | Meaning | Default |
|---|---|---|
| Long press | an input is "long" if it is held at least for this time | 1000&nbsp;ms |
| Multiple presses | maximum pause between the presses of a double or triple press. Higher values make it easier, but actions for single presses become slower | 400&nbsp;ms |
| Combinations | time for continuing a combination with the next input | 750&nbsp;ms |
| Auto-dwell click time | clicking without pressing: a left click is performed if the mouse cursor was moved and then stands still for this time. 0 = switched off | 0&nbsp;ms |

1000 ms (milliseconds) are 1 second.

## Tab General

### Global settings

These settings are valid for all profiles.

<p align="center"><img src="images/fabi/en/general.png" alt="Global settings" width="80%"><br><em>Figure 20: Global settings</em></p>

- **Keyboard layout selection:** has to be the same as on your computer or tablet.
- **Audio-Buzzer mode:** a tone shows which profile was activated: by its height, or by height and number of tones. *Disabled* switches off all tones.
- **Additional tones:** *Tones for combinations* guide you through inputs like "Button 1, then button 2": a short tone for each step, another one if the combination is complete, and two low tones if it was not continued in time. *Tones for indicating long press times* tell you that an input was held long enough. If there are several times for the same input, every further one has a higher tone.
- **Audio volume for voice messages:** from 0 (silent) to 200 percent.

### Bluetooth devices

This list shows all computers, phones and tablets which are paired with FABI. How to pair a new device is described in [Using Bluetooth](#using-bluetooth).

<p align="center"><img src="images/fabi/en/bluetooth.png" alt="Paired devices" width="80%"><br><em>Figure 21: Paired devices</em></p>

Choose an option for each device:

| Option | Meaning |
|---|---|
| Normal | the device can connect |
| Preferred | after switching on and after the end of a connection, all others have to wait 10 seconds, so that this device can connect first. If another device is connected when you select this option, it is disconnected |
| Blocked | the device can't connect any more, until you select another option |

Up to 16 devices can be paired, but only **one can be connected at a time**.

The dustbin **removes a pairing**. Please also remove it in the Bluetooth settings of the computer, phone or tablet, otherwise it can't be paired again.

### Joystick via Bluetooth

Mouse and keyboard are always available via Bluetooth. The joystick is switched off, because iPhones and iPads can have problems with it. If you want to use the joystick via Bluetooth, e.g. for games, click **Switch on joystick**. Afterwards remove the pairings on both sides, and pair the devices again. The joystick via USB is always available.

### Wi-Fi access

<p align="center"><img src="images/fabi/en/wifi.png" alt="Wi-Fi access is switched on" width="80%"><br><em>Figure 22: Wi-Fi access is switched on</em></p>

The button switches the Wi-Fi network of FABI on and off. Name of the network and address are shown below. How to use it is described in [Opening it via Wi-Fi](#opening-it-via-wi-fi).

### Device features and updates

<p align="center"><img src="images/fabi/en/updates.png" alt="Features, updates and keyboard shortcuts" width="74%"><br><em>Figure 23: Features, updates and keyboard shortcuts</em></p>

- **Features and sensors** shows what was detected.
- **Installed device firmware version:** the button opens instructions for installing the current firmware. A computer with USB connection is needed: the file is downloaded, FABI appears as a USB drive, and you copy the file to this drive. Then the device restarts automatically. Please make a [backup](#backups-and-demo-profiles) of your profiles before.
- **Reset device** deletes **all profiles** and restores the default configuration.
- **Version of this web page:** please state it if you report a problem.

**Keyboard shortcuts** of the configuration manager:

| Keys | Function |
|---|---|
| Ctrl + 1 to 5 | opens the tab with this number |
| Ctrl + Space | opens the last tab again |
| F1 | opens the user manual |

## Tab Visualization

This tab shows live what the device recognises. Use it for checking buttons and sensors.

<p align="center"><img src="images/fabi/en/visualization.png" alt="Visualization: active inputs are orange" width="85%"><br><em>Figure 24: Visualization: active inputs are orange</em></p>

- **Inputs:** active ones are highlighted.
- **Last performed actions:** which input has triggered which action.
- **Currently pressed buttons of mouse and keyboard:** shows if a key is still held.

## Optional sensors

FABI can be extended with sensors. They are detected automatically: additional tabs and inputs appear in the configuration manager.

### Sip and puff (tab Sip and Puff)

This tab determines how strongly you have to sip or puff. The settings belong to the active profile, the actions are assigned in the tab [Actions](#tab-actions).

<p align="center"><img src="images/fabi/en/sippuff.png" alt="Tab Sip and Puff with the current pressure" width="90%"><br><em>Figure 25: Tab Sip and Puff with the current pressure</em></p>

The bar in the middle shows the current pressure. Without sipping or puffing the value is about 512. Sipping makes it lower, puffing higher. The dashed lines show the lowest and highest values which were reached.

- **Sip threshold** and **puff threshold:** the input is recognised as soon as the pressure passes this value. The closer the threshold is to 512, the less effort is needed. If it is too close, inputs can be recognised unintentionally.
- **Strong sip threshold** and **strong puff threshold:** for additional actions with more effort. A strong sip or puff doesn't trigger the action for the gentle one.

Strong sips and puffs can be combined with other inputs, e.g. "Strong sip, then button 1". This way, a few inputs are sufficient for many actions.

**Copy config to all profiles** uses the thresholds for all profiles, **Reset All Thresholds** restores the default values.

### Stick (tab Stick-Config)

This tab determines what the stick is used for and how it reacts. The settings belong to the active profile.

<p align="center"><img src="images/fabi/en/stick.png" alt="Tab Stick-Config: the red dot shows the current position of the stick" width="90%"><br><em>Figure 26: Tab Stick-Config: the red dot shows the current position of the stick</em></p>

**Use stick for:**

| Option | Meaning |
|---|---|
| Mouse movement | the stick moves the mouse cursor |
| Alternative actions | every direction can perform any action, e.g. arrow keys. Assign them in the tab [Actions](#tab-actions) |
| Joystick 1, 2, 3 | the stick controls the first, second or third stick of a gamepad, e.g. for games |

**Deadzone:** small movements within this range (blue area) are ignored. Increase it if the cursor moves unintentionally, reduce it if you need too much force. With the button above the slider, you can set separate values for horizontal and vertical.

**Mounting position:** if the device is not mounted upright, adapt the directions with **Rotate right** (90 degrees with each click), **Flip X** (swaps left and right) and **Flip Y** (swaps up and down).

**Speed presets:** choose *slow*, *moderate* or *fast*, or set the values yourself with **Show more settings**:

<p align="center"><img src="images/fabi/en/stick_more.png" alt="More settings for the speed" width="85%"><br><em>Figure 27: More settings for the speed</em></p>

- **Sensitivity:** how strongly the cursor reacts to the force.
- **Maximum speed:** the cursor doesn't get faster than this.
- **Acceleration:** how quickly the cursor gets faster. Low values allow precise positioning.

**Calibrate** sets the current position as the middle position. Don't touch the stick meanwhile. This is also possible during use, with the action *Calibrate stick middle position*. **Reset** sets the displayed maximum values back.

The buttons at the bottom copy speed and deadzone, the use of the stick or the mounting position to all other profiles.

<!-- same page -->
## Using Bluetooth

### Pairing a new device

1. Set the connection of the profile which you want to use to **BT**, see [Tab Profiles](#tab-profiles), and activate this profile. The light pulses as long as nothing is connected.
2. Open the Bluetooth settings on the computer, phone or tablet and search for new devices.
3. Select **FABI** and confirm the pairing.

Devices which are already paired connect again immediately, so there is no chance for a new one. In this case, use **Pair a new device** in the tab [General](#bluetooth-devices): the current device is disconnected, and all paired devices are kept away for up to 2 minutes.

### Switching between devices

Create one profile with the connection **USB** and another one with **BT**, and assign *Load next profile* to a button. This way you switch between a computer (USB cable) and a tablet (Bluetooth).

If several devices are paired via Bluetooth, use the actions *Activate next Bluetooth device* or *Activate Bluetooth device by name*. The current device is disconnected, then the activated one has 10 seconds to connect. Bluetooth has to be switched on there.

### Phones and tablets

- **Android:** a mouse cursor appears as soon as FABI is used. For controlling apps with a few buttons, there is *Switch Access* in the accessibility settings.
- **iPhone and iPad:** switch on *AssistiveTouch* in the accessibility settings (section *Touch*) in order to see a mouse cursor. For controlling apps with a few buttons, use *Switch Control*, with keyboard actions like Space or Enter.

## Troubleshooting

| Problem | Solution |
|---|---|
| The list of devices is empty when connecting | Use a USB cable with data lines, not only a charging cable. Unplug the device, connect it again and wait some seconds. Use Chrome or Edge |
| "Connecting to device not possible" | Close other windows and programs which use the device, e.g. a second tab with the configuration manager |
| Actions don't have any effect | Check in the tab [Visualization](#tab-visualization) if the input is recognised. Check if the connection of the profile (USB or BT) is correct |
| Wrong characters are written | Choose the correct keyboard layout in the tab [General](#tab-general) |
| Actions are performed with a delay | There is also a combination, a multiple or a long press for this input, see [Which action is performed?](#which-action-is-performed) |
| A key or mouse button remains pressed | A toggle action was used: perform it once more |
| A Bluetooth device can't connect | Remove the pairing on **both** sides, wait some seconds and pair again. Check if the device is blocked, or if another one is preferred |
| iPhone or iPad has problems with the connection | Switch off the [joystick via Bluetooth](#joystick-via-bluetooth) and pair again |
| Joystick doesn't work via Bluetooth | Switch on the [joystick via Bluetooth](#joystick-via-bluetooth) and pair again |
| The page doesn't open via Wi-Fi | Switch off mobile data, open `http://10.1.1.1` in a browser, and check if another device is already connected |
| FABI doesn't react without USB cable | It went to sleep: press a button. If this doesn't help, charge the battery |
| Nothing works any more | Use **Reset device** in the tab [General](#device-features-and-updates). All profiles are deleted, so upload a backup afterwards |

If this doesn't help, please report the problem on [GitHub](https://github.com/asterics/FABI/issues) or write us an [e-mail](#contact).

## Appendix

### Macro commands

`<n>` is a number, `<text>` a text. Commands are separated by semicolons, e.g. `CL;WA 500;KW Hello!`

| Command | Function | Example |
|---|---|---|
| `CL` `CR` `CM` | click left / right / middle mouse button | |
| `CD` | double click left mouse button | |
| `HL` `HR` `HM` | hold left / right / middle mouse button | |
| `RL` `RR` `RM` | release left / right / middle mouse button | |
| `TL` `TR` `TM` | toggle left / right / middle mouse button | |
| `WU` | scroll down | |
| `WD` | scroll up | |
| `MX <n>` | move mouse horizontally | `MX 4`: to the right, `MX -4`: to the left |
| `MY <n>` | move mouse vertically | `MY 10`: down, `MY -10`: up |
| `KW <text>` | write a text | `KW Hello!` |
| `KP <keys>` | press keys and release them | `KP KEY_CTRL KEY_C` |
| `KH <keys>` | hold keys | `KH KEY_LEFT` |
| `KT <keys>` | toggle keys: press or release them | `KT KEY_SHIFT` |
| `KR <keys>` | release certain keys | `KR KEY_LEFT` |
| `RA` | release all keys and mouse buttons | |
| `WA <n>` | wait, in milliseconds | `WA 500`: half a second |
| `J0 <n>` `J1 <n>` | joystick 1: x-axis, y-axis | `J0 0`: left, `J0 512`: middle, `J0 1023`: right |
| `J2 <n>` `J3 <n>` | joystick 2: x-axis, y-axis | |
| `J4 <n>` `J5 <n>` | joystick 3: x-axis, y-axis | |
| `JP <n>` | press joystick button | `JP 1` |
| `JR <n>` | release joystick button | `JR 1` |
| `JH <n>` | set hat position: 0, 45, 90 … 315, or -1 for the middle | `JH 90`: right |
| `NE` | load next profile | |
| `LO <text>` | load profile by name | `LO Mouse` |
| `BN` | activate next Bluetooth device | |
| `BA <text>` | activate Bluetooth device by name | `BA Tablet` |
| `WF` | switch Wi-Fi access on or off | |
| `CA` | calibrate the middle position of the stick | |
| `IP <text>` | play infrared command | `IP louder` |
| `IH <text>` `IS` | hold infrared command / stop it | |

Semicolons and backslashes in a text need a backslash in front of them: `KW a\;b`. All commands for developers are described in the [source code](../../src/commands.h) and in the [protocol description](../protocol.md).

### Key names

| Group | Names |
|---|---|
| Letters | `KEY_A` to `KEY_Z` |
| Digits | `KEY_0` to `KEY_9` |
| Function keys | `KEY_F1` to `KEY_F24` |
| Modifiers | `KEY_SHIFT` `KEY_CTRL` `KEY_ALT` `KEY_RIGHT_ALT` `KEY_GUI` (Windows / Command key) `KEY_RIGHT_GUI` |
| Navigation | `KEY_UP` `KEY_DOWN` `KEY_LEFT` `KEY_RIGHT` `KEY_PAGE_UP` `KEY_PAGE_DOWN` `KEY_HOME` `KEY_END` |
| Editing | `KEY_ENTER` `KEY_SPACE` `KEY_TAB` `KEY_BACKSPACE` `KEY_DELETE` `KEY_INSERT` `KEY_ESC` |
| Other keys | `KEY_CAPS_LOCK` `KEY_NUM_LOCK` `KEY_SCROLL_LOCK` `KEY_PAUSE` `KEY_PRINTSCREEN` `KEY_MENU` |
| Punctuation | `KEY_COMMA` `KEY_PERIOD` `KEY_SEMICOLON` `KEY_MINUS` `KEY_EQUAL` `KEY_SLASH` `KEY_BACKSLASH` `KEY_LEFT_BRACE` `KEY_RIGHT_BRACE` `KEY_QUOTE` `KEY_TILDE` |
| Numeric keypad | `KEYPAD_0` to `KEYPAD_9` `KEYPAD_PLUS` `KEYPAD_MINUS` `KEYPAD_ASTERIX` `KEYPAD_SLASH` `KEYPAD_ENTER` `KEYPAD_PERIOD` |

### Further links

FABI is suitable for many applications, from controlling computers and smartphones to games and educational software. If only one or two buttons can be used, there are special programs and resources:

- [AsTeRICS Grid](https://grid.asterics.eu): flexible system for Augmentative and Alternative Communication (AAC), which can also be used with a single button. [AsTeRICS](https://www.asterics.eu) is a construction kit for assistive technologies.
- [SpecialEffect](https://www.specialeffect.org.uk): non-profit organization for accessible gaming in the UK.
- [Better Living Through Technology](https://bltt.org/introduction-to-switch-access): information about using computers with buttons, and links to many software tools.
- [OneSwitch](https://www.oneswitch.org.uk): tips for games which can be played with one button, and for adapting game consoles.
- [Click2Speak](https://www.click2speak.net): on-screen keyboard for Windows with useful functions like a selection of mouse clicks.

<!-- same page -->
## Contact

**AsTeRICS Foundation**<br>
Web page: [www.asterics-foundation.org](https://www.asterics-foundation.org)<br>
E-mail: <office@asterics-foundation.org>

### Disclaimer

The AsTeRICS Foundation does not assume any warranty or liability for the functionality of the described devices and software or for the correctness of the documentation. Furthermore, the AsTeRICS Foundation is not liable for any damage to health caused by the use of the described hardware and software. The use of the provided modules and information is at your own risk!

### Acknowledgements

We would like to thank Miriam Brenner, Fabian Schiegl and Fanny Peternell for their support in writing the original version of this manual, and Andreas Fußthaler for developing the PCB and case of a previous version.

This project was partly funded by the City of Vienna, Municipal Department for Economic Affairs, Labour and Statistics (MA 23), in the course of the R&D projects AsTeRICS Academy (14-02), ToRaDes (18-04), Knowledge Hub for Accessible Technologies (WBT, 26-02) and InDiKo (38-09) at the UAS Technikum Wien.

<p align="center"><img src="images/logo_funding.svg" alt="Logos: City of Vienna MA 23 and projects" width="70%"></p>
