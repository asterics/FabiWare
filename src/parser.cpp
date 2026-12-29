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

/**
   @name parseNumber
   @brief converts a string into a 16 bit integer
   @param str string which only contains the number
   @param allowNegative true if the number may have a leading minus
   @param result here the number is stored
   @return true if the number is valid, false for other characters or numbers which exceed the range
*/
static bool parseNumber (const char * str, bool allowNegative, int16_t * result)
{
  bool negative = allowNegative && (*str == '-');
  int32_t num = 0;
  if (negative) str++;
  if (!*str) return (false);
  for (; *str; str++) {
    if ((*str < '0') || (*str > '9')) return (false);
    num = num * 10 + (*str - '0');
    if (num > INT16_MAX) return (false);
  }
  *result = negative ? -num : num;
  return (true);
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
    return (parseNumber(number, atCommands[i].partype == PARTYPE_INT, &result->num));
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
  else console.println("???");       // command not recognized!
}


// the states of the parser for incoming bytes
enum ParserState { WAIT_FOR_A, WAIT_FOR_T, WAIT_FOR_SPACE, READ_COMMAND, SKIP_COMMAND };

static struct Parser {
  enum ParserState state;
  uint16_t cmdlen;
  char command[WORKINGMEM_SIZE];
} parsers[PORT_COUNT];             // commands of different connections can arrive at the same time

void resetParser (enum ConsolePort port) { parsers[port].state = WAIT_FOR_A; }

void parseByte (enum ConsolePort port, int newByte)  // parse an incoming command byte, perform command if valid
{
  enum ParserState &state = parsers[port].state;
  uint16_t &cmdlen = parsers[port].cmdlen;
  char *command = parsers[port].command;
  bool endOfLine = (newByte == '\r') || (newByte == '\n');

  switch (state) {
    case WAIT_FOR_A:
      if (toupper(newByte) == 'A') state = WAIT_FOR_T;
      break;

    case WAIT_FOR_T:
      if (toupper(newByte) == 'T') state = WAIT_FOR_SPACE;
      else if (toupper(newByte) != 'A') state = WAIT_FOR_A;
      break;

    case WAIT_FOR_SPACE:
      state = WAIT_FOR_A;
      if (endOfLine) console.println("OK");    // reply to "AT"
      else if (newByte == ' ') {
        cmdlen = 0;
        state = READ_COMMAND;
      }
      else console.println("?");
      break;

    case READ_COMMAND:
      if (endOfLine) {
        command[cmdlen] = 0;
        state = WAIT_FOR_A;
        parseCommand(command);
      }
      else if (cmdlen >= WORKINGMEM_SIZE - 1) {   // do not execute incomplete commands
        console.println("E: command too long");
        state = SKIP_COMMAND;
      }
      else command[cmdlen++] = newByte;
      break;

    case SKIP_COMMAND:
      if (endOfLine) state = WAIT_FOR_A;
      break;
  }
}
