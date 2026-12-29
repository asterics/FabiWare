/*
      FabiWare - AsTeRICS Foundation
      For more info please visit: https://www.asterics-foundation.org

      Module: commands.h - implementation of the AT-commands, header file


   Supported AT-commands:
   (sent via serial interface, 115200 baud, using spaces between parameters.  Enter (<cr>, ASCII-code 0x0d) finishes a command)

          AT                returns "OK"
          AT ID             returns a description of the device in JSON format: version, features, available inputs, live channels and settings
                            (see documentation in doc/protocol.md)

    Triggers: when does the device perform which action?

          AT TR <conditions> : <AT command>    perform an AT command (without "AT") when the conditions are met
                            replaces an existing trigger with the same conditions; the action NC removes it
                            conditions consist of 1-5 steps, separated by ">":
                               press(<input>)              press an input
                               press(<input>,<count>)      press an input 2-5 times (see AT MP)
                               long(<input>)               long press (see AT LP)
                               long(<input>,<ms>)          long press with individual time
                               release(<input>)            release an input
                            e.g. "AT TR press(b1) : KH KEY_A"                       hold key "A" as long as button 1 is pressed
                                 "AT TR press(b1,2) > press(strongsip) : CL"        double-press button 1, then strong sip: left click
                                 "AT TR long(b2) > press(up) : KP KEY_PAGE_UP"      long-press button 2, then move the stick up
                            the names of all available inputs are reported by AT ID (e.g. b1, up, sip, strongpuff)
                            if a trigger is the beginning of a longer one, its action is delayed until it is clear
                            that the longer one does not occur (see AT TO)
          AT TR list        prints all triggers of the current profile
          AT TR clear       removes all triggers of the current profile
          AT TR delete <conditions>      removes one trigger

          AT BM <uint>      former command for assigning actions to buttons (only for compatibility with settings of firmware versions < 4)

    USB HID commands:

          AT CL             click left mouse button
          AT CR             click right mouse button
          AT CM             click middle mouse button
          AT CD             click double with left mouse button

          AT HL             hold the left mouse button (automatic release when user action has ended)
          AT HR             hold the right mouse button (automatic release when user action has ended)
          AT HM             hold the middle mouse button (automatic release when user action has ended)

          AT RL             release the left mouse button
          AT RR             release the right mouse button
          AT RM             release the middle mouse button

          AT TL             toggle the left mouse button
          AT TR             toggle the right mouse button (without parameter; see below for AT TR with parameters)
          AT TM             toggle the middle mouse button

          AT WU             move mouse wheel up
          AT WD             move mouse wheel down
          AT WS <uint>      set mouse wheel stepsize (e.g. "AT WS 3" sets the wheel stepsize to 3 rows)

          AT MX <int>       move mouse in x direction (e.g. "AT MX 4" moves cursor 4 pixels to the right)
          AT MY <int>       move mouse in y direction (e.g. "AT MY -10" moves cursor 10 pixels up)

          AT J0 <int>       set joystick axis0 (stick 1 x-axis, e.g. "AT J0 512" sets the x-axis of the left stick to middle position)
          AT J1 <int>       set joystick axis1 (stick 1 y-axis, e.g. "AT J1 1023" sets the y-axis of the left stick to full down position)
          AT J2 <int>       set joystick axis2 (stick 2 x-axis, e.g. "AT J2 0" sets the x-axis of the right stick to full left position)
          AT J3 <int>       set joystick axis3 (stick 2 y-axis)
          AT J4 <int>       set joystick axis4 (stick 3 x-axis)
          AT J5 <int>       set joystick axis5 (stick 3 y-axis)
          AT JP <int>       press joystick button (e.g. "AT JP 1" presses joystick button 1, automatic release when user action has ended)
          AT JR <int>       release joystick button (e.g. "AT JR 2" releases joystick button 2)
          AT JH <int>       set joystick hat position (e.g. "AT JH 45" sets joystick hat to 45 degrees)
                            possible values are: 0, 45, 90, 135, 180, 225, 270, 315 and -1 to set center position)

          AT KW <string>    keyboard write string (e.g." AT KW Hello!" writes "Hello!")
          AT KP <string>    key press: press keys once (automatic release after all keys were pressed)
                            (e.g. "AT KP KEY_UP" presses the "Cursor-Up" key, "AT KP KEY_CTRL KEY_ALT KEY_DELETE" presses all three keys)
          AT KH <string>    key hold: hold keys (automatic release when user action is done)
                            (e.g. "AT KH KEY_A" presses the "A" key until  "AT KR KEY_A" is sent)
          AT KT <string>    key toggle: "sticky" hold keys (key will be pressed until "AT KT" command is sent again or a "AT KR" command is sent)
                            in contrast to "AT KH" a finished user action does not release the keys
                            (e.g. "AT KT KEY_A" presses the "A" key until  "AT KT KEY_A" is sent again.)

                            for a list of supported key idientifier strings see below !

          AT KR <string>    key release: releases all keys identified in the string
          AT RA             release all: releases all currently pressed keys and buttons
          AT KL <string>    change keyboard layout. No parameter prints the currently used layout. 
                            Currently supported: de_DE, en_US, es_ES, fr_FR, it_IT, sv_SE, da_DK.

    Cursor control / force sensor settings:

          AT CA           calibration of zeropoint
          AT AX <uint>    acceleration x-axis  (0-255)
          AT AY <uint>    acceleration y-axis  (0-255)
          AT DX <uint>    deadzone x-axis  (0-1000)
          AT DY <uint>    deadzone y-axis  (0-1000)
          AT MS <uint>    maximum speed  (0-100)
          AT AC <uint>    acceleration time (0-100)
          AT RO <uint>    orientation: rotates the stick (0,90,180,270)
          AT FX <uint>    flip x: swap left and right (0=off, 1=on; applied after the rotation)
          AT FY <uint>    flip y: swap up and down (0=off, 1=on; applied after the rotation)
          AT SB <uint>    select a sensorboard (profile-ID), adjusts signal processing parameters (0-3)

      Sip and Puff settings:

          AT TS <uint>    treshold for sip action  (0-512)
          AT TP <uint>    treshold for puff action (512-1023)
          AT SP <uint>    treshold for strong puff (512-1023)
          AT SS <uint>    treshold for strong sip (0-512)

    Housekeeping and storage commands:
    
          AT SA <string>  save current settings and triggers as profile of given name (up to 40 characters, e.g. "AT SA mouse1")
          AT LO <string>  load the profile of given name (e.g. "AT LO mouse1"), without name: next profile
          AT LA           load all profiles (displays names and profileSettings of all stored profiles)
          AT LI           list numbers and names of all profiles
          AT NE           next profile will be loaded (wrap around after last profile)
          AT DE <string>  delete profile of given name (deletes all stored profiles if no string parameter is given)
          AT MV <from> <to>        move a profile to another position, e.g. "AT MV 2 0" makes the third profile the first one
          AT RN <number> <string>  rename a profile, e.g. "AT RN 0 mouse"; actions which load this profile (AT LO) are adapted
                          (numbers start with 0, see AT LI)
          AT RS           resets FABI settings and restores default configuration (deletes EEPROM and restores the default profile)
          AT RE           perform a reboot (SW-reset)

    Paired Bluetooth devices, <address> as printed by AT BP list (FlipMouse: needs firmware v0.5.0 of the Bluetooth module):

          AT BP list               prints all paired devices (JSON)
          AT BP pair               pairing mode: disconnects the current device and refuses all known devices, until a new one was paired (max. 2 minutes)
                                   (FlipMouse: up to 3 devices can be connected, only the oldest one is disconnected if there is no free connection)
          AT BP pair stop          ends the pairing mode
          AT BP remove <address>   removes a pairing
          AT BP log                prints the last Bluetooth events (time in ms, event, value), for troubleshooting
          AT BP prefer <address>   preferred device: after the start and after the end of a connection, other devices have to wait 10 seconds
                                   (only one device can be preferred; if another one is currently connected, it is disconnected)
                                   (FlipMouse: only this device receives mouse and keyboard actions while it is connected)
          AT BP block <address>    a blocked device can't connect any more
          AT BP allow <address>    normal device: neither preferred nor blocked
          AT BN                    activate the next device, e.g. as action of a button: it becomes the preferred device (blocked devices are skipped)
                                   (FlipMouse: next one of the connected devices)
          AT BA <string>           activate the device with the given name or address, e.g. "AT BA Office PC"
                                   (FlipMouse: only possible if it is connected)

    Joystick via Bluetooth, off by default (can cause problems with iPhones and iPads). Pair the computer or phone again after a change:

          AT BJ on                 mouse, keyboard and joystick via Bluetooth
          AT BJ off                only mouse and keyboard
          AT BJ state              prints the current state (JSON)

    Wi-Fi access point which hosts the web GUI (FlipMouse: needs firmware v0.5.0 of the Bluetooth module):

          AT WF                    starts or stops the access point, e.g. as action of a button
          AT WF state              prints state, network name and address of the web GUI (JSON)
          AT WF on                 starts the access point (switched off again after 10 minutes without a connected web GUI)
          AT WF off                stops the access point
          AT WF log                prints the last network requests, for troubleshooting

    Bluetooth Add-On specific commands (only supported by FlipMouse):
     
          AT BC <string>  sends parameter to external UART (mostly ESP32 Bluetooth Addon)
          AT BR <uint>    resets the ESP32 bluetooth module (connected to RP 2040 on ArduinoNanoConnect board)  // NOTE: changed for RP2040! 
                          0: start its firmware, 1: start the boot loader in the ESP32 chip,
                          2: like 1, and connect it directly with USB until the program on the PC closes the connection (used by the web GUI
                             for updating the firmware of the module)
          AT UG           start addon upgrade, Serial ports are transparent until ("$FIN") is received.


    Reporting and Audio feedback commands:

          AT SC <string>  change profile color: given string 0xRRGGBB                           
          AT SR           start live reports: JSON objects, starting with "LIVE" (current state) or "EVENT" (input or trigger activity)
          AT ER           end live reports
          AT LM <uint>    learn mode for the given number of seconds (0-60, 0=off): inputs are reported, but do not perform actions
          AT AT <string>  audio transfer: start reception of a wav file of given name (if name is empty, current profile number is used)
                          (the file will be created in the local file system, existing files will be overwritten)
          AT AP <string>  audio play: start playback a wav file of given name (if name is empty, current profile number is used)
          AT AR <string>  audio remove: removes an audio file (if name is empty, current profile number is used)
          AT AL           audio list: list all available audio files
          AT AV <uint>    audio volume: audio volume (0-200 %)
          AT AB <uint>    audio buzzer mode: 0=off, 1=height, 2=height and count (of the profile number)
          AT AS <uint>    audio guide for triggers: 0=muted, 1=tones for the steps of trigger sequences, 2=tone when a long press time has passed, 3=both (needs AT AB 1 or 2)

    Time and threshold settings:
          AT AD <int>     time threshold for automatic dwell-click (e.g. "AT DW 700" creates a left click 700 ms after mouse movement, 0=disable)
          AT LP <int>     time threshold for long-press (e.g. "AT LP 1500" select the long-press-function of a button after 1500ms hold time, 0=default)
          AT MP <int>     time threshold for multi-press (e.g. "AT MP 400" sets the threshold for time between multiple presses to 400 ms, 0=default)
          AT TO <int>     timeout for sequences: maximum time between two steps of a trigger, in ms (0=default)
 
    Mode change and others:
          AT MM <uint>    mouse mode: cursor on (uint==1) or alternative functions on (uint==0)
          AT SW           switch between mouse cursor and alternative functions
          AT BT <uint>    set bluetooth mode, 1=USB only, 2=BT only, 3=both(default)
                          (e.g. AT BT 2 -> send HID commands only via BT if BT-daughter board is available)
          AT MA <string>  execute a command macro containing multiple commands (separated by semicolon)
                          example: "AT MA MX 100;MY 100;CL;"  use backslash to mask semicolon: "AT MA KW \;;CL;" writes a semicolon and then clicks left
          AT WA <uint>    wait (given in milliseconds, useful for macro commands)
          AT NC           no command (idle operation)

    Infrared-specific commands:

          AT IR <string>  record new infrared code and store it under given name (e.g. "AT IR vol_up")
          AT IP <string>  play infrared code with given name (e.g. "AT IP vol_up")
          AT IH <string>  play and hold the infrared code with given name
          AT IS           stop currently playing infrared code
          AT IC <string>  clear infrared code with given name (e.g. "AT IC vol_up")
          AT IW           wipe infrared memory (clear all codes)
          AT IL           lists all stored infrared command names
          AT IT <uint>    set code timeout value for IR Recording, in microseconds (default: 15000)

   supported key identifiers for key commands (AT KP/KH/KR/KT):

    KEY_A   KEY_B   KEY_C   KEY_D    KEY_E   KEY_F   KEY_G   KEY_H   KEY_I   KEY_J    KEY_K    KEY_L
    KEY_M   KEY_N   KEY_O   KEY_P    KEY_Q   KEY_R   KEY_S   KEY_T   KEY_U   KEY_V    KEY_W    KEY_X
    KEY_Y   KEY_Z   KEY_1   KEY_2    KEY_3   KEY_4   KEY_5   KEY_6   KEY_7   KEY_8    KEY_9    KEY_0
    KEY_F1  KEY_F2  KEY_F3  KEY_F4   KEY_F5  KEY_F6  KEY_F7  KEY_F8  KEY_F9  KEY_F10  KEY_F11  KEY_F12

    KEY_RIGHT   KEY_LEFT       KEY_DOWN        KEY_UP          KEY_ENTER    KEY_ESC   KEY_BACKSPACE   KEY_TAB
    KEY_HOME    KEY_PAGE_UP    KEY_PAGE_DOWN   KEY_DELETE      KEY_INSERT   KEY_END   KEY_NUM_LOCK    KEY_SCROLL_LOCK
    KEY_SPACE   KEY_CAPS_LOCK  KEY_PAUSE       
    KEY_SHIFT   KEY_CTRL       KEY_ALT         KEY_RIGHT_ALT   KEY_GUI      KEY_RIGHT_GUI
    KEY_SLASH   KEY_BACKSLASH  KEY_LEFT_BRACE  KEY_RIGHT_BRACE KEY_QUOTE    KEY_TILDE    
    KEY_MINUS   KEY_SEMICOLON  KEY_EQUAL       KEY_COMMA       KEY_PERIOD   KEY_MENU
    KEY_PLUS    KEY_ASTERISK   KEY_DOT         KEY_COLON       KEY_HASH
    
    KEYPAD_1        KEYPAD_2       KEYPAD_3        KEYPAD_4         KEYPAD_5        KEYPAD_6   
    KEYPAD_7        KEYPAD_8       KEYPAD_9        KEYPAD_0         KEYPAD_SLASH    KEYPAD_MINUS    KEYPAD_PLUS
    KEYPAD_ENTER    KEYPAD_PERIOD  KEYPAD_ASTERIX


   This program is free software; you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; See the GNU General Public License:
   http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _COMMANDS_H_
#define _COMMANDS_H_


/**
   list of all AT commands: identifier and type of the parameter (see parser.h).
   The enumeration CMD_xx and the table atCommands[] are created from this list.
*/
#define AT_COMMANDS(X) \
  /* ID and ButtonMode */                                                        \
  X(ID, NONE) X(BM, UINT)                                                        \
  /* mouse */                                                                    \
  X(CL, NONE) X(CR, NONE) X(CM, NONE) X(CD, NONE)                                \
  X(PL, NONE) X(PR, NONE) X(PM, NONE)                                            \
  X(HL, NONE) X(HR, NONE) X(HM, NONE)                                            \
  X(RL, NONE) X(RR, NONE) X(RM, NONE)                                            \
  X(TL, NONE) X(TR, STRING) X(TM, NONE)                                          \
  X(WU, NONE) X(WD, NONE) X(WS, UINT)                                            \
  X(MX, INT) X(MY, INT)                                                          \
  /* joystick */                                                                 \
  X(J0, INT) X(J1, INT) X(J2, INT) X(J3, INT)                                    \
  X(J4, INT) X(J5, INT)                                                          \
  X(JP, INT) X(JR, INT) X(JH, INT)                                               \
  /* keyboard */                                                                 \
  X(KW, STRING) X(KP, STRING) X(KH, STRING) X(KT, STRING)                        \
  X(KR, STRING) X(RA, NONE) X(KL, STRING)                                        \
  /* profiles */                                                                    \
  X(SA, STRING) X(LO, STRING) X(LA, NONE) X(LI, NONE)                            \
  X(NE, NONE) X(DE, STRING) X(MV, STRING) X(RN, STRING) X(RS, NONE) X(RE, NONE)  \
  /* profile settings & reporting */                                                \
  X(NC, NONE) X(BT, UINT) X(SC, STRING)                                          \
  X(SR, NONE) X(ER, NONE) X(CA, NONE)                                            \
  /* macros */                                                                   \
  X(MA, STRING) X(WA, UINT)                                                      \
  /* sip&puff */                                                                 \
  X(TS, UINT) X(TP, UINT) X(SP, UINT) X(SS, UINT)                                \
  /* infrared */                                                                 \
  X(IR, STRING) X(IP, STRING) X(IH, STRING) X(IS, NONE)                          \
  X(IC, STRING) X(IW, NONE) X(IL, NONE) X(IT, UINT)                              \
  /* 2D mouse cursor control */                                                  \
  X(MM, UINT) X(SW, NONE)                                                        \
  X(AX, UINT) X(AY, UINT) X(DX, UINT) X(DY, UINT)                                \
  X(MS, UINT) X(AC, UINT) X(RO, UINT) X(SB, UINT)                                \
  X(FX, UINT) X(FY, UINT)                                                        \
  /* audio feedback */                                                           \
  X(AT, STRING) X(AP, STRING) X(AR, STRING) X(AL, NONE)                          \
  X(AV, UINT) X(AB, UINT) X(AS, UINT)                                            \
  /* timing */                                                                   \
  X(AD, UINT) X(LP, UINT) X(MP, UINT) X(TO, UINT)                                \
  /* learn mode */                                                               \
  X(LM, UINT)                                                                    \
  /* Bluetooth, Wi-Fi */                                                         \
  X(BP, STRING) X(BN, NONE) X(BA, STRING) X(BJ, STRING) X(WF, STRING)

#ifdef FLIPMOUSE
#define AT_COMMANDS_BT_ADDON(X) \
  /* BT-Housekeeping / FM-Only */        \
  X(BC, STRING) X(BR, UINT) X(UG, NONE)
#else
#define AT_COMMANDS_BT_ADDON(X)
#endif

enum atCommands {
  #define COMMAND_ID(name, type) CMD_##name,
  AT_COMMANDS(COMMAND_ID)
  AT_COMMANDS_BT_ADDON(COMMAND_ID)
  #undef COMMAND_ID
  NUM_COMMANDS
};

/**
   atCommandType struct
   holds AT command string and paramter type identifiers
*/
struct atCommandType {
    char atCmd[3];
    uint8_t  partype;
};

/**
   extern declaration of static variables
   which shall be accessed from other modules
*/
extern const struct atCommandType atCommands[];

/**
   @name performCommand (called from parser.cpp)
   @brief performs a particular action/AT command
   @param cmd AT command identifier
   @param par1 numeric parameter for the command
   @param keystring string parameter for the command
   @param periodicMouseMovement if true, mouse will continue moving after action, otherwise only one movement
   @return none
*/
void performCommand (uint8_t cmd, int16_t par1, char * keystring, int8_t periodicMouseMovement);

#endif
