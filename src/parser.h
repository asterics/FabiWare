/*
   FabiWare - AsTeRICS Foundation
   For more info please visit: https://www.asterics-foundation.org

   Module: parser.h - implementation of the parser for serial commands and parameters

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; See the GNU General Public License:
   http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _PARSER_H_
#define _PARSER_H_

#include "console.h"

/**
   constant definitions of identifiers for supported parameter types
*/
#define PARTYPE_NONE  0
#define PARTYPE_UINT  1
#define PARTYPE_INT   2
#define PARTYPE_STRING  3

/**
   @name parseByte
   @brief parses AT command input
   @param port connection which has sent the character, see console.h
   @param newByte incoming character, to be fed into parsing state machine
   @return none
*/
void parseByte (enum ConsolePort port, int newByte);

/** Discards an incomplete command */
void resetParser (enum ConsolePort port);


/**
   result of splitCommand()
*/
struct ParsedCommand {
  uint8_t cmd;      // AT command identifier, see commands.h
  int16_t num;      // numeric parameter
  char * param;     // string parameter, or 0 if the command has none
};

/** True while commands are read from a stored profile: suppresses the acknowledge of AT TR */
extern bool commandsFromFile;

/**
   @name splitCommand
   @brief detects command identifier and parameter of an AT command, but does not perform the command
   @param cmdstr AT command without leading "AT "; result->param points into this string
   @param result detected command
   @return true if the command and its parameter are valid
*/
bool splitCommand (char * cmdstr, struct ParsedCommand * result);

/**
   @name parseCommand
   @brief parses a detected AT command
   @param cmdstr pointer to a string which contains the AT command identifier and parameter
   @return none
*/
void parseCommand (char * cmdstr);

#endif
