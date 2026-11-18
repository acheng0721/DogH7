#ifndef MOTOR_COMMAND_H
#define MOTOR_COMMAND_H

#include <stdint.h>

typedef enum { MOTOR_COMMAND_POSITION, MOTOR_COMMAND_VELOCITY,
               MOTOR_COMMAND_STOP, MOTOR_COMMAND_QUERY } MotorCommandKind;
#define MOTOR_COMMAND_AXIS_COUNT (3U)
typedef struct {
  MotorCommandKind kind;
  float a, b, c;
  float speeds_rad_s[MOTOR_COMMAND_AXIS_COUNT];
  uint8_t has_position_speeds; /* 0: legacy L command retains configured speeds. */
} MotorCommand;
typedef struct { char data[64]; uint8_t length; uint8_t discard; } MotorCommandParser;
typedef enum { MOTOR_PARSE_NONE, MOTOR_PARSE_READY, MOTOR_PARSE_ERROR } MotorParseResult;

void MotorCommand_Reset(MotorCommandParser *parser);
/* Position: AL..V..BL..V..CL..V..E; legacy L forms remain accepted; V requires A/B/C. */
MotorParseResult MotorCommand_Feed(MotorCommandParser *parser, uint8_t byte,
                                  MotorCommand *command);

#endif
