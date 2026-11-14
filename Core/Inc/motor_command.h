#ifndef MOTOR_COMMAND_H
#define MOTOR_COMMAND_H

#include <stdint.h>

typedef enum { MOTOR_COMMAND_POSITION, MOTOR_COMMAND_VELOCITY,
               MOTOR_COMMAND_STOP, MOTOR_COMMAND_QUERY } MotorCommandKind;
typedef struct { MotorCommandKind kind; float a; float b; float c; } MotorCommand;
typedef struct { char data[64]; uint8_t length; uint8_t discard; } MotorCommandParser;
typedef enum { MOTOR_PARSE_NONE, MOTOR_PARSE_READY, MOTOR_PARSE_ERROR } MotorParseResult;

void MotorCommand_Reset(MotorCommandParser *parser);
/* CDC byte stream: L/V requires A, B, C in order; E terminates each command. */
MotorParseResult MotorCommand_Feed(MotorCommandParser *parser, uint8_t byte,
                                  MotorCommand *command);

#endif
