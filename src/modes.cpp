/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: modes.cpp: implementation of stick operation and special modes

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#include "modes.h"
#include "gpio.h"
#include "tone.h"
#include "sensors.h"
#include "actions.h"
#include "input/sources.h"
#include "input/triggers.h"

/**
   forward declarations of module-internal functions
*/
void handleMovement(); 

void applyOrientation()
{
  int x = currentState.xRaw, y = currentState.yRaw;
  switch (profileSettings.ro) {
    case 90:  currentState.xRaw = -y; currentState.yRaw = x;  break;
    case 180: currentState.xRaw = -x; currentState.yRaw = -y; break;
    case 270: currentState.xRaw = y;  currentState.yRaw = -x; break;
  }
  if (profileSettings.fx) currentState.xRaw = -currentState.xRaw;
  if (profileSettings.fy) currentState.yRaw = -currentState.yRaw;
}

#ifdef FLIPMOUSE
/** A very long press of the internal button unpairs all BT hosts */
static void checkUnpairing()
{
  static int checkPairing = 0;
  if ((digitalRead(input_map[0]) == LOW) && !isFirstButtonIgnored()) {     // (starts Wi-Fi if pressed at power-up)
    checkPairing++;
    if (checkPairing == 800) {   // approx 4 sec.
      makeTone(TONE_BT_PAIRING, 0);
      unpairAllBT();
      checkPairing = 0;
    }
  } else checkPairing = 0;
}
#endif

void handleUserInteraction()
{
  uint32_t now = millis();

  #ifdef FLIPMOUSE
    checkUnpairing();
  #endif

  updateLearnMode();
  updateSources(now);     // read all inputs, see input/sources.cpp
  updateTriggers(now);    // perform delayed actions, see input/triggers.cpp
  handleMovement();
}

/**
   @name getAccelFactor
   @brief calculates acceleration for mouse pointer movements 
          according to sensordata and acceleration settings 
   @return float value of current acceleration factor
*/
float getAccelFactor() {
  static float accelFactor=0;
  static int xo = 0, yo = 0;
  static float accelMaxForce = 0;

  if (currentState.force == 0) {
    accelFactor = 0;
    accelMaxForce = 0;
  }
  else {
    if (currentState.force > accelMaxForce) accelMaxForce = currentState.force;
    if (currentState.force > accelMaxForce * 0.8f) {
      if (accelFactor < 1.0f)
        accelFactor += ((float)profileSettings.ac / 5000000.0f);
    }
    else if (accelMaxForce > 0) accelMaxForce *= 0.99f;

    if (currentState.force < accelMaxForce * 0.6f)  accelFactor *= 0.995f;
    if (currentState.force < accelMaxForce * 0.4f)  accelFactor *= 0.99f;

    float dampingFactor = fabsf(currentState.x - xo) + fabsf(currentState.y - yo);
    accelFactor *= (1.0f - dampingFactor / 1000.0f);
    xo = currentState.x; yo = currentState.y;
  }
  return(accelFactor);
}

/**
   @name acceleratedMouseMove
   @brief performs accelerated mouse pointer movement
   @param accelFactor current acceleration factor
   @return none
*/
void acceleratedMouseMove(float accelFactor) {
  static float accumXpos = 0;
  static float accumYpos = 0;
  float moveValX, moveValY;

  if (getForceSensorType() != FORCE_FABI_GENERIC)
  {
    moveValX = currentState.x * (float)profileSettings.ax * accelFactor;
    moveValY = currentState.y * (float)profileSettings.ay * accelFactor;
  }
  else {
    moveValX = currentState.xRaw * (float)profileSettings.ax / 50;
    moveValY = currentState.yRaw * (float)profileSettings.ay / 50;
  }

  float actSpeed =  sqrtf (moveValX * moveValX + moveValY * moveValY);
  float max_speed = (float)profileSettings.ms / 3.0f;

  if (actSpeed > max_speed) {
    moveValX *= (max_speed / actSpeed);
    moveValY *= (max_speed / actSpeed);
    accelFactor *= 0.98f;
  }

  accumXpos += moveValX;
  accumYpos += moveValY;

  int xMove = (int)accumXpos;
  int yMove = (int)accumYpos;
  
  if ((xMove != 0) || (yMove != 0)) {
    mouseMove(xMove, yMove);
  }

  accumXpos -= xMove;
  accumYpos -= yMove;
}

/**
   @name scaleJoystickAxis
   @brief scales/crops coordinate values to joystick coordinates (0-1023, centered around 512)
   @param val x/y coordinate value to be scaled
   @return integer value for joystick coordinate
*/
int scaleJoystickAxis (float val) {
  int axis = 512 + (int) (val / 50);
  if (axis < 0) axis = 0; 
  else if (axis > 1023) axis = 1023;
  return (axis);
}

/**
   @name handleMovement
   @brief performs an action or movement according to the current sensorData and mode of operation
   @return none
*/
void handleMovement() 
{
  NB_DELAY_START(mouseAxis, MOUSE_MINIMUM_SEND_INTERVAL)
    int moveX=0, moveY=0;
    
    // handle accelerated mouse cursor movement induced by button actions
    if (currentState.autoMoveX == 0) {
      currentState.autoMoveXTimestamp = 0;
    } else {
      if (currentState.autoMoveXTimestamp == 0) 
        currentState.autoMoveXTimestamp = millis();
      else {
        float f= (float)(millis() - currentState.autoMoveXTimestamp) / (float)MOUSE_AUTOMOVE_ACCELERATION_TIME;
        if (f > 1.0f) f = 1.0f;
        moveX=currentState.autoMoveX * f;
      }
    }
    if (currentState.autoMoveY == 0) {
      currentState.autoMoveYTimestamp = 0;
    } else {
      if (currentState.autoMoveYTimestamp == 0) 
        currentState.autoMoveYTimestamp = millis();
      else {
        float f= (float)(millis() - currentState.autoMoveYTimestamp) / (float)MOUSE_AUTOMOVE_ACCELERATION_TIME;
        if (f > 1.0f) f = 1.0f;
        moveY=currentState.autoMoveY * f;
      }
    }
    if ((moveX != 0) || (moveY != 0))  mouseMove(moveX, moveY);  // perform mouse movement
  NB_DELAY_END

  if (globalSettings.thresholdAutoDwell && currentState.mouseMoveTimestamp) {
    if (millis() - currentState.mouseMoveTimestamp >= globalSettings.thresholdAutoDwell) {
      #ifdef DEBUG_OUTPUT
          console.println("Autodwell Click");
      #endif
      mousePress(MOUSE_LEFT);
      currentState.clickReleaseTimestamp = millis() + DEFAULT_CLICK_TIME;
      currentState.mouseMoveTimestamp = 0;
    }
  }
  if ((currentState.clickReleaseTimestamp) && (millis() > currentState.clickReleaseTimestamp)) {
    mouseRelease(MOUSE_LEFT);
    currentState.clickReleaseTimestamp = 0;
  }

  #ifdef RP2350
    if (currentState.x || currentState.y) {   // if there is any movement
      userActivity(); // keep system from going into dormant mode (see lpwFuncs.h)
    }
  #endif

  // no movement while the stick is used for a trigger (e.g. strong sip, then stick up)
  bool suspended = stickMovementSuspended();
  float x = suspended ? 0 : currentState.x;
  float y = suspended ? 0 : currentState.y;

  switch (profileSettings.stickMode) {  

    case STICKMODE_MOUSE:   // handle mouse stick mode
      if (!suspended) acceleratedMouseMove(getAccelFactor());
      break; 
     
    case STICKMODE_ALTERNATIVE:  // stick directions perform actions, see StickSource in input/sources.cpp
      break;
      
    case STICKMODE_JOYSTICK_1:
      { NB_DELAY_START(gamepadAxis, GAMEPAD_MINIMUM_SEND_INTERVAL)
        joystickAxis(0,scaleJoystickAxis(x * profileSettings.ax));
        joystickAxis(1,scaleJoystickAxis(y * profileSettings.ay));
      NB_DELAY_END }
      break;

    case STICKMODE_JOYSTICK_2:
      { NB_DELAY_START(gamepadAxis, GAMEPAD_MINIMUM_SEND_INTERVAL)
        joystickAxis(2,scaleJoystickAxis(x * profileSettings.ax));
        joystickAxis(3,scaleJoystickAxis(y * profileSettings.ay));
      NB_DELAY_END }
      break;

    case STICKMODE_JOYSTICK_3:
      { NB_DELAY_START(gamepadAxis, GAMEPAD_MINIMUM_SEND_INTERVAL)
        joystickAxis(4,scaleJoystickAxis(x * profileSettings.ax));
        joystickAxis(5,scaleJoystickAxis(y * profileSettings.ay));
      NB_DELAY_END }
      break;
  }
}
