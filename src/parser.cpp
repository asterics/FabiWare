/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: parser.cpp - implementation of the parser for serial commands and parameters

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/  


#include "FabiWare.h"
#include "parser.h"

uint8_t readstate = 0;

/**
   @name get_uint
   @brief converts a string into an unsigned integer (max 16 bit!)
   @param str pointer to string
   @param result pointer to 16 bit integer where result shall be stored
   @return true if conversion valid, false if wrong characters detected
*/
uint8_t get_uint(char * str, int16_t * result)
{
  int num = 0;
  if ((str == 0) || (*str == 0)) return (0);
  while (*str)
  {
    if ((*str >= '0') && (*str <= '9'))
      num = num * 10 + (*str - '0');
    else return (0);
    str ++;
  }
  *result = num;
  return (1);
}

/**
   @name get_int
   @brief converts a string into an signed integer (max 16 bit!)
   @param str pointer to string
   @param result pointer to 16 bit integer where result shall be stored
   @return true if conversion valid, false if wrong characters detected
*/
uint8_t get_int(char * str, int16_t * result)
{
  int16_t num, fact;
  if (str == 0) return (0);
  if (*str == '-') {
    fact = -1;
    str++;
  } else fact = 1;
  if (!get_uint(str, &num)) return (0);
  *result = num * fact;
  // Serial.println(*result);
  return (1);
}

bool commandsFromFile = false;

bool splitCommand (char * cmdstr, struct ParsedCommand * result)
{
  while (*cmdstr == ' ') cmdstr++;
  if (!cmdstr[0] || !cmdstr[1] || (cmdstr[2] && (cmdstr[2] != ' '))) return (false);

  char * param = cmdstr[2] ? cmdstr + 3 : cmdstr + 2;
  result->num = 0;
  result->param = 0;

  for (int i = 0; i < NUM_COMMANDS; i++)
  {
    if (strncasecmp(cmdstr, atCommands[i].atCmd, 2)) continue;
    result->cmd = i;
    if (atCommands[i].partype == PARTYPE_NONE) return (true);
    if (atCommands[i].partype == PARTYPE_STRING) {
      result->param = param;
      return (true);
    }
    // numeric parameter: ignore everything after the number
    char number[8];
    int len = 0;
    while (*param == ' ') param++;
    while (*param && (*param != ' ') && (len < (int)sizeof(number) - 1)) number[len++] = *param++;
    number[len] = 0;
    if (atCommands[i].partype == PARTYPE_UINT) return (get_uint(number, &result->num));
    return (get_int(number, &result->num));
  }
  return (false);
}

void parseCommand (char * cmdstr)
{
#ifdef DEBUG_OUTPUT_FULL
  DEBUG_OUT.print("parseCommand:"); DEBUG_OUT.println(cmdstr);
#endif
  struct ParsedCommand c;
  if (splitCommand(cmdstr, &c)) performCommand(c.cmd, c.num, c.param, 0);
  else Serial.println("???");       // command not recognized!
}


void parseByte (int newByte)  // parse an incoming commandbyte from serial interface, perform command if valid
{
  static uint16_t cmdlen = 0;
  
switch (readstate) {
  case 0:
	if ((newByte == 'A') || (newByte == 'a')) readstate++;
	break;
  case 1:
	if ((newByte == 'T') || (newByte == 't')) readstate++; else readstate = 0;
	break;
  case 2:
	if ((newByte == '\r') || (newByte == '\n')) // AT reply: "OK"
	{
	  Serial.println("OK");
	  readstate = 0;
	}
	else if (newByte == ' ') {
	  cmdlen = 0;
	  readstate++;
	}
	else goto err;
	break;
  case 3:
	if ((newByte == '\r') || (newByte == '\n'))
	{ workingmem[cmdlen] = 0;  parseCommand((char *)workingmem);
	  readstate = 0;
	}
	else if (cmdlen >= WORKINGMEM_SIZE - 1) {   // do not execute incomplete commands
	  Serial.println("E: command too long");
	  readstate = 4;
	}
	else workingmem[cmdlen++] = newByte;
	break;
  case 4:   // skip the rest of a command which is too long
	if ((newByte == '\r') || (newByte == '\n')) readstate = 0;
	break;
	default: err: Serial.println("?"); readstate = 0;
	}
}
