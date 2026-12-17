#ifndef MOTOR_COMMAND_H
#define MOTOR_COMMAND_H

#include <stdint.h>

typedef enum { MOTOR_COMMAND_POSITION, MOTOR_COMMAND_VELOCITY,
               MOTOR_COMMAND_SINGLE_VELOCITY,
               MOTOR_COMMAND_STOP, MOTOR_COMMAND_QUERY,
               MOTOR_COMMAND_SET_ZERO, MOTOR_COMMAND_HOME,
               MOTOR_COMMAND_SET_DRIVE_ZERO,
               MOTOR_COMMAND_LOG_SUMMARY,
               MOTOR_COMMAND_LOG_DUMP,
               MOTOR_COMMAND_LOG_CLEAR } MotorCommandKind;
#define MOTOR_COMMAND_LOG_ALL_AXES (0xFFU)
#ifndef DOGH7_MOTOR1_CALIBRATION
#define DOGH7_MOTOR1_CALIBRATION 0
#endif
#if DOGH7_MOTOR1_CALIBRATION
#define MOTOR_COMMAND_AXIS_COUNT (1U)
#else
#define MOTOR_COMMAND_AXIS_COUNT (12U)
#endif
#define MOTOR_COMMAND_AXIS_LABELS "ABCDEFabcdef"
typedef struct {
  MotorCommandKind kind;
  uint8_t axis;
  uint8_t has_speed; /* Position mode: 0 = MIT pure PD, 1 = constant-speed ramp. */
  float values[MOTOR_COMMAND_AXIS_COUNT];
  float speeds_rad_s[MOTOR_COMMAND_AXIS_COUNT];
  float home_contact_nm, home_abort_nm, home_travel_deg;
} MotorCommand;
#define MOTOR_COMMAND_FRAME_CAPACITY (512U) /* Up to 511 bytes before Z. */
typedef struct { char data[MOTOR_COMMAND_FRAME_CAPACITY]; uint16_t length; uint8_t discard; } MotorCommandParser;
typedef enum { MOTOR_PARSE_NONE, MOTOR_PARSE_READY, MOTOR_PARSE_ERROR } MotorParseResult;

void MotorCommand_Reset(MotorCommandParser *parser);
/* Z ends ordinary frames. ZERO<axis> also accepts a newline or a USB idle gap. */
MotorParseResult MotorCommand_Feed(MotorCommandParser *parser, uint8_t byte,
                                  MotorCommand *command);

#endif
