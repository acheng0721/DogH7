#include "motor_command.h"
#include <stddef.h>

void MotorCommand_Reset(MotorCommandParser *parser)
{
  parser->length = 0U;
  parser->discard = 0U;
}

/* Deliberately accept decimal notation only: no NaN, infinity or exponent. */
static int decimal(const char **cursor, float *output)
{
  const char *p = *cursor;
  float value = 0.0f, fraction = 0.1f;
  int sign = 1, digits = 0;
  if (*p == '+' || *p == '-') { if (*p == '-') sign = -1; p++; }
  while (*p >= '0' && *p <= '9')
  {
    value = value * 10.0f + (float)(*p++ - '0');
    if (value > 1000000.0f) return 0;
    digits++;
  }
  if (*p == '.')
  {
    p++;
    while (*p >= '0' && *p <= '9')
    {
      value += (float)(*p++ - '0') * fraction;
      fraction *= 0.1f;
      digits++;
    }
  }
  if (digits == 0) return 0;
  *cursor = p;
  *output = value * (float)sign;
  return 1;
}

static int parse(const char *data, MotorCommand *command)
{
  MotorCommand result = {0};
  if ((data[0] == 'S' || data[0] == 'Q') && data[1] == '\0')
  {
    result.kind = data[0] == 'S' ? MOTOR_COMMAND_STOP : MOTOR_COMMAND_QUERY;
  }
  else if (data[0] == 'A')
  {
    /* AL30V0.3BL30V0.3CL30V0.3, followed by the stream terminator E. */
    const char *p = data;
    float *values[MOTOR_COMMAND_AXIS_COUNT] = {&result.a, &result.b, &result.c};
    result.kind = MOTOR_COMMAND_POSITION;
    result.has_position_speeds = 1U;
    for (uint8_t i = 0U; i < MOTOR_COMMAND_AXIS_COUNT; i++)
    {
      if (*p++ != (char)('A' + i) || *p++ != 'L' || !decimal(&p, values[i]) ||
          *p++ != 'V' || !decimal(&p, &result.speeds_rad_s[i])) return 0;
    }
    if (*p != '\0') return 0;
  }
  else
  {
    if (data[0] != 'L' && data[0] != 'V') return 0;
    result.kind = data[0] == 'L' ? MOTOR_COMMAND_POSITION : MOTOR_COMMAND_VELOCITY;
    const char *p = data + 1;
    if (*p++ != 'A' || !decimal(&p, &result.a)) return 0;
    if (result.kind == MOTOR_COMMAND_POSITION && *p == 'V')
    {
      float *values[MOTOR_COMMAND_AXIS_COUNT] = {&result.a, &result.b, &result.c};
      result.has_position_speeds = 1U;
      for (uint8_t i = 0; i < MOTOR_COMMAND_AXIS_COUNT; i++)
      {
        char axis = (char)('A' + i);
        if (i != 0U &&
            (*p++ != 'L' || *p++ != axis || !decimal(&p, values[i]))) return 0;
        if (*p++ != 'V' || *p++ != axis || !decimal(&p, &result.speeds_rad_s[i])) return 0;
      }
      if (*p != '\0') return 0;
    }
    else
    {
      if (*p++ != 'B' || !decimal(&p, &result.b)) return 0;
      if (*p++ != 'C' || !decimal(&p, &result.c) || *p != '\0') return 0;
    }
  }
  *command = result;
  return 1;
}

MotorParseResult MotorCommand_Feed(MotorCommandParser *parser, uint8_t byte,
                                  MotorCommand *command)
{
  if (byte == 'E' || byte == '\r' || byte == '\n')
  {
    if (parser->length == 0U && parser->discard == 0U) return MOTOR_PARSE_NONE;
    parser->data[parser->length] = '\0';
    int valid = byte == 'E' && parser->discard == 0U && parse(parser->data, command);
    MotorCommand_Reset(parser);
    return valid ? MOTOR_PARSE_READY : MOTOR_PARSE_ERROR;
  }
  if (parser->discard != 0U) return MOTOR_PARSE_NONE;
  if (byte < 0x21U || byte > 0x7eU || parser->length >= sizeof(parser->data) - 1U)
    parser->discard = 1U;
  else parser->data[parser->length++] = (char)byte;
  return MOTOR_PARSE_NONE;
}
