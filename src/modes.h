/*
   FabiWare - AsTeRICS Foundation
   For more info please visit: https://www.asterics-foundation.org

   Module: modes.h - implementation of stick operation and special modes, header file

   For a list of supported AT commands, see commands.h / commands.cpp

   This program is free software; you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; See the GNU General Public License:
   http://www.gnu.org/licenses/gpl-3.0.en.html

*/


#ifndef _MODES_H_
#define _MODES_H_

/**
   constant definitions of stick modes
*/
#define STICKMODE_ALTERNATIVE     0
#define STICKMODE_MOUSE           1
#define STICKMODE_JOYSTICK_1      2
#define STICKMODE_JOYSTICK_2      3
#define STICKMODE_JOYSTICK_3      4

/**
   @name handleUserInteraction
   @brief applies all movement / action handling according to movement data and button modes of current profile
   @return none
*/
void handleUserInteraction();

/**
   @name applyOrientation
   @brief adapts the raw stick values (currentState) to the mounting position of the device: rotation (AT RO), then flip x / y (AT FX, AT FY)
   @return none
*/
void applyOrientation();

#endif
