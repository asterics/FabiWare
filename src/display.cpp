/*

  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: display.cpp - implementation of the Oled display functions 
  The utilized library is https://github.com/greiman/SSD1306Ascii

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include <Arduino.h>
#include "FabiWare.h"
#include "gpio.h"
#include "SSD1306Ascii.h"
#include "SSD1306AsciiWire.h"
#include "display.h"
#include "fonts/Adafruit5x7.h"
#include "sensors.h"

#define SCREEN_ADDRESS 0x3C
#define DISPLAY_BIG_CHARS  10   // double sized characters which fit into one line
#define DISPLAY_LINE_CHARS 20   // small characters per line

#define SCREEN_INT (1<<0)
#define SCREEN_EXT (1<<1)

uint8_t displayAvailable=0;   // indicates if LCD was found on I2C bus
uint8_t countDisplay = 0;     // how many display instances are used in oleds[]
uint8_t displayPaused=0;      // if true, display updates are paused

SSD1306AsciiWire *oleds[2];    // pointers to the display driver class (can be multiple displays)

/**
   @name initDisplay
   @param uint8_t useWire1:  true if Wire1 should be used, else use Wire
   @return uint_t: returns true if display was found, else false

   initialises the i2c-communication and display module, prints out module name
*/
uint8_t initDisplay () {
  displayAvailable=0;
  countDisplay = 0;

  // check if LCD is found on Wire0 (internal)
  Wire.beginTransmission(SCREEN_ADDRESS);  
  if (!Wire.endTransmission()) {
    displayAvailable |= SCREEN_INT;
    oleds[countDisplay] = new SSD1306AsciiWire(Wire);
    countDisplay++;
  }

  // check if OLED is found on Wire1 (EXT connector)
  Wire1.beginTransmission(SCREEN_ADDRESS);  
  if (!Wire1.endTransmission()) {
    displayAvailable |= SCREEN_EXT;
    oleds[countDisplay] = new SSD1306AsciiWire(Wire1);
    countDisplay++;
  }

  //init all displays
  for(int i = 0; i<countDisplay; i++) {
    oleds[i]->begin(&Adafruit128x32, SCREEN_ADDRESS);
    oleds[i]->setFont(Adafruit5x7_mod);
  }

  return displayAvailable;
}

/**
   @name displayClear
   @param none
   @return none

   clears the display and sets correct rotation and display mode
*/
void displayClear(void) {
  for(int i = 0; i<countDisplay; i++) {
    oleds[i]->clear();
    if (profileSettings.ro>90) oleds[i]->displayRemap(true);
    else oleds[i]->displayRemap(false);
    oleds[i]->setInvertMode(false);
  }
}


/**
   @name displayMessage
   @param char * msg: string which is printed
   @return none

   clears the display and prints message (center line, double sized)
*/
void displayMessage(char * msg) {
  if (!displayAvailable) return;
  SensorAccess access;    // the display can be connected to the same I2C bus
  displayClear();
  for(int i = 0; i<countDisplay; i++) {
    oleds[i]->set2X();
    oleds[i]->setCursor(5,1);
    oleds[i]->print(msg);  
  }

}

/**
   @name displayProfileName
   @brief prints the name of the active profile: short names double sized, long names in two lines of small letters
   (above and below the battery status)
   @return none
*/
static void displayProfileName(SSD1306AsciiWire *oled) {
  const char *name = profileSettings.profileName;
  oled->setFont(Adafruit5x7);         // our own font contains battery symbols instead of ! " # $ % &
  if (strlen(name) <= DISPLAY_BIG_CHARS) {
    oled->set2X();
    oled->setCursor(5,1);
    oled->print(name);
  } else {
    uint8_t count = 0;
    oled->set1X();
    oled->setCursor(5,0);
    for (; *name; name++) {
      if ((uint8_t)*name >= 0x80) continue;     // not available in this font
      if (count++ == DISPLAY_LINE_CHARS) oled->setCursor(5,2);
      oled->write(*name);
    }
  }
  oled->setFont(Adafruit5x7_mod);
}

/**
   @name displayUpdate
   @param none
   @return none

   clear display, then print current profilename and mode information
*/
void displayUpdate(void) {
  if ((!displayAvailable) || (displayPaused)) return;
  SensorAccess access;
  displayClear();
  for(int i = 0; i<countDisplay; i++) {
    displayProfileName(oleds[i]);  
    oleds[i]->set1X();

    // display modes for FLipPad
    #ifdef FLIPPAD
      oled->setCursor(100,0);
      switch (profileSettings.stickMode) {
        case 0:
        case 1: oleds[i]->print("Stk"); break;
        case 2:
        case 3:
        case 4: oleds[i]->print("Joy"); break;
      }
    #endif  

    oleds[i]->setCursor(100,3);
    switch (profileSettings.bt) {
      case 1: oleds[i]->print("USB"); break;
      case 2: oleds[i]->print("BT"); break;
      case 3: oleds[i]->print("both"); break;
    }
  }
  #ifdef FABI
    batteryDisplay(true);
  #endif
}


/**
   @name pauseDisplayUpdates
   @param pause: if true, display updates will be paused
   @brief allows to bypass display updates
   @return none
*/
void pauseDisplayUpdates(uint8_t pause) {
  displayPaused=pause;
}


/**
   @name batteryDisplay
   @param refresh: if false (default), only changes will be drawn
   @brief Display the battery status/percentage
   @return none
*/
void batteryDisplay(bool refresh){
  if (!displayAvailable) return;
  static int iconState=0, oldIconState=0;

  #ifdef RP2350   // low power / battery support only available for RP2350

  switch(currentState.MCPSTAT){
    case MCPSTAT_LOW: 
      if (currentState.usbConnected) iconState=(iconState+1)%4;
      else iconState=currentState.currentBattPercent/33;
      break;
    case MCPSTAT_HIGH:
      if (currentState.usbConnected) iconState=4;
      else iconState=currentState.currentBattPercent/33;
      break;
    default:
      iconState=-1;    
  }
  #endif

  // only draw if we have a change or a refresh was explicitly requested!
  if (refresh || (oldIconState != iconState)) {
    SensorAccess access;
    for(int i = 0; i<countDisplay; i++) {
      oleds[i]->set1X();
      oleds[i]->clear(105, 128, 1, 1);
      oleds[i]->setCursor(110, 1);
      oleds[i]->setLetterSpacing(0);
      switch (iconState) {
        case -1: oleds[i]->print("-?-");  break;
        case  0: oleds[i]->print("!\"#"); break;
        case  1: oleds[i]->print("$\"#"); break;
        case  2: oleds[i]->print("$$#");  break;
        case  3: oleds[i]->print("$$&");  break;
        case  4: oleds[i]->setCursor(105, 1); 
        oleds[i]->print("100%"); break;
      }
      oleds[i]->setLetterSpacing(1);
    }
    oldIconState = iconState;
  }
}
