#ifndef MOTOR_COMMAND_H
#define MOTOR_COMMAND_H

#include <stdint.h>

typedef enum { MOTOR_COMMAND_POSITION, MOTOR_COMMAND_VELOCITY,
               MOTOR_COMMAND_STOP, MOTOR_COMMAND_QUERY } MotorCommandKind;
#define MOTOR_COMMAND_AXIS_COUNT (6U)
typedef struct {
  MotorCommandKind kind;
  float values[MOTOR_COMMAND_AXIS_COUNT];
  float speeds_rad_s[MOTOR_COMMAND_AXIS_COUNT];
} MotorCommand;
#define MOTOR_COMMAND_FRAME_CAPACITY (256U) /* Up to 255 bytes before Z. */
typedef struct { char data[MOTOR_COMMAND_FRAME_CAPACITY]; uint16_t length; uint8_t discard; } MotorCommandParser;
typedef enum { MOTOR_PARSE_NONE, MOTOR_PARSE_READY, MOTOR_PARSE_ERROR } MotorParseResult;

void MotorCommand_Reset(MotorCommandParser *parser);
/* Six ordered axes A..F; Z ends every frame. Position: AL..V..BL..V.....FL..V..Z. */
MotorParseResult MotorCommand_Feed(MotorCommandParser *parser, uint8_t byte,
                                  MotorCommand *command);

#endif
