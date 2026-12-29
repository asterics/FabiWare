/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: commands.cpp - implementation of the AT-commands
  For a description of the supported commands see: commands.h

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#include "accesspoint.h"
#include "blejoystick.h"
#include "eeprom.h"
#include "display.h"
#include "infrared.h"
#include "gpio.h"
#include "tone.h"
#include "modes.h"
#include "keys.h"
#include "parser.h"
#include "reporting.h"
#include "sensors.h"
#include "actions.h"
#include "pairings.h"
#include "btmodule.h"
#include <hardware/watchdog.h>

/**
   atCommands this is the array containing all supported AT commands,
   it consists of the AT command identifier (e.g. "ID" for command "AT ID")
   and the identifier for the parameter data type of this command (e.g. PARTYPE_STRING)
*/
const struct atCommandType atCommands[] PROGMEM = {
  #define COMMAND_ENTRY(name, type) {#name, PARTYPE_##type},
  AT_COMMANDS(COMMAND_ENTRY)
  AT_COMMANDS_BT_ADDON(COMMAND_ENTRY)
  #undef COMMAND_ENTRY
};

/**
   answers to commands which change the storage
*/
static void answer(enum StorageResult result)
{
  switch (result) {
    case STORAGE_OK: console.println("OK"); break;
    case STORAGE_ERR_NOT_FOUND: console.println("E: not found"); break;
    case STORAGE_ERR_EXISTS: console.println("E: name already exists"); break;
    case STORAGE_ERR_NAME: console.println("E: invalid name"); break;
    case STORAGE_ERR_FULL: console.println("E: storage full"); break;
  }
}

/**
   loads a profile and applies its settings, returns false if it does not exist
*/
static bool activateProfile(int nr, bool playTone)
{
  release_all();
  pauseDisplayUpdates(true);
  bool found = (nr >= 0) && loadProfile(nr, playTone);
  setKeyboardLayout(profileSettings.kbdLayout);
  pauseDisplayUpdates(false);
  displayUpdate();
  return found;
}

static int nextProfile()
{
  return (currentState.actProfile + 1 < profileCount()) ? currentState.actProfile + 1 : 0;
}

/**
   @name performCommand (called from parser.cpp)
   @brief performs a particular action/AT command
   @param cmd AT command identifier
   @param par1 numeric parameter for the command
   @param keystring string parameter for the command
   @param periodicMouseMovement if true, mouse will continue moving after action, otherwise only one movement
   @return none
*/
void performCommand (uint8_t cmd, int16_t par1, char * keystring, int8_t periodicMouseMovement)
{
  static uint8_t legacyButton = 0;   // to remember the button number for the former button-mode-assignment "AT BM"

  if (legacyButton && (cmd != CMD_BM))  // last command was BM: use current command as action of this button (but do not perform it)
  {
    assignLegacyButton(legacyButton - 1, cmd, par1, keystring ? keystring : "");
    legacyButton = 0;
    return;
  }

  switch (cmd) {
    case CMD_ID:
      reportCapabilities();
      break;

    case CMD_BM:
      legacyButton = 0;
      if ((par1 > 0) && (par1 <= NUMBER_OF_PHYSICAL_BUTTONS + 16)) legacyButton = par1;
      else  console.println("?");
      break;

    case CMD_CL:
      mousePress(MOUSE_LEFT);
      delay(DEFAULT_CLICK_TIME);
      mouseRelease(MOUSE_LEFT);
      break;
    case CMD_CR:
      mousePress(MOUSE_RIGHT);
      delay(DEFAULT_CLICK_TIME);
      mouseRelease(MOUSE_RIGHT);
      break;
    case CMD_CD:
      mousePress(MOUSE_LEFT);
      delay(DEFAULT_CLICK_TIME);
      mouseRelease(MOUSE_LEFT);
      delay(DEFAULT_CLICK_TIME);
      mousePress(MOUSE_LEFT);
      delay(DEFAULT_CLICK_TIME);
      mouseRelease(MOUSE_LEFT);
      break;
    case CMD_CM:
      mousePress(MOUSE_MIDDLE);
      delay(DEFAULT_CLICK_TIME);
      mouseRelease(MOUSE_MIDDLE);
      break;
    case CMD_PL:  // for compatibility to v2.5 and below
    case CMD_HL:
      mousePress(MOUSE_LEFT);
      break;
    case CMD_PR:  // for compatibility to v2.5 and below
    case CMD_HR:
      mousePress(MOUSE_RIGHT);
      break;
    case CMD_PM:  // for compatibility to v2.5 and below
    case CMD_HM:
      mousePress(MOUSE_MIDDLE);
      break;
    case CMD_TL:
      mouseToggle(MOUSE_LEFT);
      break;
    case CMD_TR:
      if (keystring && *keystring) triggerCommand(keystring);
      else mouseToggle(MOUSE_RIGHT);
      break;
    case CMD_TM:
      mouseToggle(MOUSE_MIDDLE);
      break;
    case CMD_RL:
      mouseRelease(MOUSE_LEFT);
      break;
    case CMD_RR:
      mouseRelease(MOUSE_RIGHT);
      break;
    case CMD_RM:
      mouseRelease(MOUSE_MIDDLE);
      break;
    case CMD_WU:
      mouseScroll(-profileSettings.ws);
      break;
    case CMD_WD:
      mouseScroll(profileSettings.ws);
      break;
    case CMD_WS:
      profileSettings.ws = par1;
      break;
    case CMD_MX:
      if (periodicMouseMovement) currentState.autoMoveX = par1;
      else mouseMove(par1, 0);
      break;
    case CMD_MY:
      if (periodicMouseMovement) currentState.autoMoveY = par1;
      else mouseMove(0, par1);
      break;
    case CMD_AD:
      globalSettings.thresholdAutoDwell = par1;
      break;
    case CMD_LP:
      globalSettings.thresholdLongPress = (par1 > 0) ? par1 : DEFAULT_LONG_PRESS_TIME;
      updateTriggerTimings();
      break;
    case CMD_MP:
      globalSettings.thresholdMultiPress = (par1 > 0) ? par1 : DEFAULT_MULTI_PRESS_TIME;
      updateTriggerTimings();
      break;
    case CMD_TO:
      globalSettings.thresholdSequence = (par1 > 0) ? par1 : DEFAULT_SEQUENCE_TIME;
      updateTriggerTimings();
      break;
    case CMD_LM:
      startLearnMode(par1);
      break;
    case CMD_J0:
      joystickAxis(0,par1);
      break;
    case CMD_J1:
      joystickAxis(1,par1);
      break;
    case CMD_J2:
      joystickAxis(2,par1);
      break;
    case CMD_J3:
      joystickAxis(3,par1);
      break;
    case CMD_J4:
      joystickAxis(4,par1);
      break;
    case CMD_J5:
      joystickAxis(5,par1);
      break;
    case CMD_JP:
      joystickButton(par1, 1);
      break;
    case CMD_JR:
      joystickButton(par1, 0);
      break;
    case CMD_JH:
      joystickHat(par1);
      break;

    case CMD_KW:
      if (keystring) keyboardPrint(keystring);
      break;
    case CMD_KP:
      if (keystring) pressKeys(keystring);
      break;
    case CMD_KH:
      if (keystring) holdKeys(keystring);
      break;
    case CMD_KT:
      if (keystring) toggleKeys(keystring);
      break;
    case CMD_KR:
      if (keystring) releaseKeys(keystring);
      break;
    case CMD_KL:
      //change keyboard layout.
      if(strnlen(keystring,5) == 5) {
        if(setKeyboardLayout(keystring)) {
          strncpy(profileSettings.kbdLayout, keystring, 5);
        } else console.println("NOK: supported layouts: de_DE, en_US, es_ES, fr_FR, it_IT, sv_SE, da_DK");
      } else { 
        printKeyboardLayout(); 
      }
      break;
    case CMD_RA:
      release_all();
      break;

    case CMD_SA:
      release_all();
      answer(saveProfile(keystring));
      makeTone(TONE_INDICATE_PUFF, 0);
      break;
    case CMD_LO:
      answer(activateProfile(*keystring ? findProfile(keystring) : nextProfile(), true) ? STORAGE_OK : STORAGE_ERR_NOT_FOUND);
      break;
    case CMD_LA:
      release_all();
      printAllProfiles();
      break;
    case CMD_LI:
      release_all();
      listProfiles();
      console.println("OK");  // send AT command acknowledge
      break;
    case CMD_NE:
      if (!activateProfile(nextProfile(), true)) answer(STORAGE_ERR_NOT_FOUND);
      audioPlayback(0);
      break;
    case CMD_DE:
      release_all();
      if (*keystring) {
        bool wasActive = findProfile(keystring) == currentState.actProfile;
        enum StorageResult result = deleteProfile(keystring);
        if (wasActive) activateProfile(currentState.actProfile, false);
        answer(result);
      } else {
        deleteAllProfiles();
        answer(STORAGE_OK);
      }
      break;
    case CMD_MV:
      {
        int from, to;
        if (sscanf(keystring, "%d %d", &from, &to) == 2) answer(moveProfile(from, to));
        else answer(STORAGE_ERR_NOT_FOUND);
      }
      break;
    case CMD_RN:
      {
        char *name;
        int nr = strtol(keystring, &name, 10);
        if ((name == keystring) || (*name != ' ')) answer(STORAGE_ERR_NOT_FOUND);
        else answer(renameProfile(nr, name + 1));
        displayUpdate();
      }
      break;
    case CMD_RS:
      deleteAllProfiles();
      profileSettings = defaultProfileSettings;
      loadDefaultTriggers();
      saveProfile(defaultProfileSettings.profileName);
      activateProfile(0, true);
      answer(STORAGE_OK);
      break;
    case CMD_RE:
      watchdog_reboot(0, 0, 10);
      while (1) { continue; }     
      break;
    case CMD_NC:
      break;

    case CMD_MM:
      profileSettings.stickMode = par1;
      displayUpdate();
      
#ifdef DEBUG_OUTPUT_FULL
      if (profileSettings.stickMode == STICKMODE_MOUSE)
        DEBUG_OUT.println("mouse function activated");
      else if (profileSettings.stickMode >= STICKMODE_JOYSTICK_1)
        DEBUG_OUT.println("joystick function activated");
      else DEBUG_OUT.println("alternative functions activated");
#endif
      break;
    case CMD_SW:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("switch mouse / alternative function");
#endif
      initBlink(6, 15);
      if (profileSettings.stickMode == STICKMODE_ALTERNATIVE)  profileSettings.stickMode = STICKMODE_MOUSE;
      else profileSettings.stickMode = STICKMODE_ALTERNATIVE;
      break;
    case CMD_SR:
      reportPorts |= console.selected();
      break;
    case CMD_ER:
      reportPorts &= ~console.selected();
      break;
    case CMD_CA:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("start calibration");
#endif
      initBlink(10, 20);
      startSensorCalibration();
      makeTone(TONE_CALIB, 0);
      break;
    case CMD_AX:
      profileSettings.ax = par1;
      break;
    case CMD_AY:
      profileSettings.ay = par1;
      break;
    case CMD_DX:
      profileSettings.dx = par1;
      break;
    case CMD_DY:
      profileSettings.dy = par1;
      break;
    case CMD_MS:
      profileSettings.ms = par1;
      break;
    case CMD_AC:
      profileSettings.ac = par1;
      break;
    case CMD_MA:
      {
        char *cmd_copy_ptr, backslash;
        uint16_t len;
        char *current = (char *)malloc(strlen(keystring) + 1);
        if (!current) break;
#ifdef DEBUG_OUTPUT_FULL
        DEBUG_OUT.print("execute macro:"); DEBUG_OUT.println(keystring);
#endif

        // do the macro stuff: feed single commands to parser, seperator: ';'
        cmd_copy_ptr = keystring;
        while (*cmd_copy_ptr)
        {
          len = 0; backslash = 0;
          while ((*cmd_copy_ptr) && ((*cmd_copy_ptr != ';') || backslash))
          {
            if ((*cmd_copy_ptr == '\\') && (!backslash))   // check for escape character
              backslash = 1;
            else  {
              current[len++] = *cmd_copy_ptr;
              backslash = 0;
            }
            cmd_copy_ptr++;
          }
          current[len] = 0;
          parseCommand(current);
          if (*cmd_copy_ptr) cmd_copy_ptr++;
        }
        free(current);
      }
      break;
    case CMD_WA:
      delay(par1);
      break;
    case CMD_TS:
      profileSettings.ts = par1;
      break;
    case CMD_TP:
      profileSettings.tp = par1;
      break;
    case CMD_SP:
      profileSettings.sp = par1;
      break;
    case CMD_SS:
      profileSettings.ss = par1;
      break;
    case CMD_SB:
      if ((par1 >= 0) && (par1 <= 7)) {
        if (profileSettings.sb != par1) {
          profileSettings.sb = par1;
          startSensorCalibration();  // initiate calibration for new sensorboard profile!
          initBlink(10, 20);
          makeTone(TONE_CALIB, 0);
          rp2040.fifo.push_nb(par1); // tell the other core to switch sensorboard profile
        }
      }
#ifdef DEBUG_OUTPUT_FULL
      else {
        DEBUG_OUT.print("invalid sensorboard profile ignored: ");
        DEBUG_OUT.println(par1);
      }
#endif
      break;
    case CMD_SC:
#ifdef DEBUG_OUTPUT_FULL
       DEBUG_OUT.print ("profile color: ");DEBUG_OUT.println (keystring);
       DEBUG_OUT.println((uint32_t)strtol(keystring, NULL, 0));
#endif
      profileSettings.sc = (uint32_t)strtol(keystring, NULL, 0);
      break;

    case CMD_RO:
      profileSettings.ro = par1;
      displayUpdate();
      break;
    case CMD_FX:
      profileSettings.fx = par1 ? 1 : 0;
      break;
    case CMD_FY:
      profileSettings.fy = par1 ? 1 : 0;
      break;
    case CMD_BT:
      profileSettings.bt = par1;
      displayUpdate();
      break;

    case CMD_IR:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("record IR command");
#endif
      if (keystring) {
        if ((strlen(keystring) > 0) && (strlen(keystring) < MAX_NAME_LEN-1))
          record_IR_command(keystring);
        else answer(STORAGE_ERR_NAME);
      }
      break;
    case CMD_IP:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("play IR command");
#endif
      if (keystring)
        play_IR_command(keystring);
      break;
    case CMD_IH:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("hold IR command");
#endif
      if (keystring) {
        if ((strlen(keystring) > 0) && (strlen(keystring) < MAX_NAME_LEN))
          hold_IR_command(keystring);
      }
      break;
    case CMD_IS:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("stop IR command");
#endif
      stop_IR_command();
      break;
    case CMD_IL:
      list_IR_commands();
      console.println("OK");  // send AT command acknowledge
      break;
    case CMD_IC:
      if (keystring) {
        answer(delete_IR_command(keystring) ? STORAGE_OK : STORAGE_ERR_NOT_FOUND);
      }
      break;
    case CMD_IT:
      set_IR_timeout(par1);
      break;
    case CMD_IW:
      wipe_IR_commands();
      console.println("OK");  // send AT command acknowledge
      break;

    case CMD_AT:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("transfer audio file");
#endif
      audioTransfer(keystring);
      break;

    case CMD_AP:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("play audio file");
#endif
      audioPlayback(keystring);
      break;

    case CMD_AR:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("remove audio file");
#endif
      audioRemove(keystring);
      break;

    case CMD_AL:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("list audio file");
#endif
      audioList();
      break;

    case CMD_AV:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("audio volume");
#endif
      if ((par1>=0) && (par1<=200))
        globalSettings.audioVolume=par1;
      break;

    case CMD_AB:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("audio buzzer mode");
#endif
      globalSettings.buzzerMode=par1;
      break;

    case CMD_AS:
#ifdef DEBUG_OUTPUT_FULL
      DEBUG_OUT.println("audio guide for triggers");
#endif
      if ((par1 >= 0) && (par1 <= (GUIDE_TONES_SEQUENCE | GUIDE_TONES_LONGPRESS))) globalSettings.guideTones = par1;
      break;

    case CMD_BP:
      pairingCommand(keystring);
      break;

    case CMD_BN:
      activateNextHost();
      break;

    case CMD_BA:
      activateHost(keystring);
      break;

    case CMD_BJ:
      bleJoystickCommand(keystring);
      break;

    case CMD_WF:
      performAccessPointCommand(keystring);
      break;

    #ifdef FLIPMOUSE
      case CMD_BC:
        if (isBluetoothAvailable()) {
          
          beginBTModuleMessage();
          Serial_AUX.write(keystring);
          Serial_AUX.write('\n'); //terminate command
          

          digitalWrite (6,!digitalRead (6));
        }
        break;
      case CMD_UG:
        if (console.selected() == PORT_MASK(PORT_WEB)) {    // the module can't receive its own firmware this way
          console.println("E: only possible via USB");
          break;
        }
        //we set this flag here, flushing & disabling serial port is done in loop()
        addonUpgrade = BTMODULE_UPGRADE_START;
        console.println("Starting upgrade for BT addon!");
        // Command for upgrade sent to ESP - triggering reset into factory reset mode
        beginBTModuleMessage();
        Serial_AUX.println("$UG");
        // delaying to ensure that UART command is sent and received
        delay(500);
        break;  
      case CMD_BR:
        if (par1 == 2 && console.selected() == PORT_MASK(PORT_WEB)) {
          console.println("E: only possible via USB");
          break;
        }
        resetBTModule (par1);
        if (par1 == 2) {      // data are forwarded in loop()
          startBTModulePassThrough();
          addonUpgrade = BTMODULE_UPGRADE_BOOTLOADER;
          console.println("ESP32 boot loader ready");
        }
        break;
    #endif 
  }
}
