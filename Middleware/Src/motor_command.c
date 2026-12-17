//用于实现电机命令解析功能，包括重置解析器、喂入字节数据以及解析电机命令等功能。
#include "motor_command.h"
#include <stddef.h>
#include <string.h>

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

static int axis_index(char label)
{
  if (label >= 'A' && label <= 'F') return (int)(label - 'A');
  if (label >= 'a' && label <= 'f') return 6 + (int)(label - 'a');
  return -1;
}

static int parse(const char *data, MotorCommand *command)
{
  static const char labels[] = MOTOR_COMMAND_AXIS_LABELS;
  MotorCommand result = {0};
  if (strncmp(data, "ZERO", 4) == 0 && data[4] != '\0' && data[5] == '\0')
  {
    int axis = axis_index(data[4]);
    if (axis < 0) return 0;
    result.kind = MOTOR_COMMAND_SET_DRIVE_ZERO;
    result.axis = (uint8_t)axis;
  }
  else
#if DOGH7_MOTOR1_CALIBRATION
  if (data[0] == 'H')
  {
    const char *p = data+1;
    result.kind = MOTOR_COMMAND_HOME;
    if (*p++ != 'A' || *p++ != 'T' || !decimal(&p,&result.home_contact_nm) ||
        *p++ != 'V' || !decimal(&p,&result.speeds_rad_s[0]) ||
        *p++ != 'D' || !decimal(&p,&result.home_travel_deg) ||
        *p++ != 'M' || !decimal(&p,&result.home_abort_nm) || *p != '\0') return 0;
  }
  else if (data[0] == 'O' && data[1] == 'A' && data[2] == '\0')
    result.kind = MOTOR_COMMAND_SET_ZERO;
  else
#endif
  if ((data[0] == 'S' || data[0] == 'Q') && data[1] == '\0')
  {
    result.kind = data[0] == 'S' ? MOTOR_COMMAND_STOP : MOTOR_COMMAND_QUERY;
  }
  else if (data[0] == 'L')
  {
    if (data[1] == '\0')
    {
      result.kind = MOTOR_COMMAND_LOG_SUMMARY;
    }
    else if (data[1] == 'C' && data[2] == '\0')
    {
      result.kind = MOTOR_COMMAND_LOG_CLEAR;
    }
    else if (data[1] == 'D' && data[2] == '\0')
    {
      result.kind = MOTOR_COMMAND_LOG_DUMP;
      result.axis = MOTOR_COMMAND_LOG_ALL_AXES;
    }
    else if (data[1] == 'D' && data[2] != '\0' && data[3] == '\0')
    {
      int axis = axis_index(data[2]);
      if (axis < 0 || (uint8_t)axis >= MOTOR_COMMAND_AXIS_COUNT) return 0;
      result.kind = MOTOR_COMMAND_LOG_DUMP;
      result.axis = (uint8_t)axis;
    }
    else return 0;
  }
  else if (axis_index(data[0]) >= 0 && data[1] == 'V')
  {
    int axis = axis_index(data[0]);
    const char *p = data + 2;
    float speed = 0.0f;
    if ((uint8_t)axis >= MOTOR_COMMAND_AXIS_COUNT || !decimal(&p, &speed) || *p != '\0')
      return 0;
    result.kind = MOTOR_COMMAND_SINGLE_VELOCITY;
    result.axis = (uint8_t)axis;
    result.values[axis] = speed;
  }
  else if (data[0] == 'A')
  {
    const char *p = data;
    result.kind = MOTOR_COMMAND_POSITION;
    for (uint8_t i = 0U; i < MOTOR_COMMAND_AXIS_COUNT; i++)
    {
      if (*p++ != labels[i] || *p++ != 'L' || !decimal(&p, &result.values[i])) return 0;
#if DOGH7_MOTOR1_CALIBRATION
      result.has_speed = 1U;
      if (*p++ != 'V' || !decimal(&p, &result.speeds_rad_s[i])) return 0;
#else
      if (i == 0U) result.has_speed = (*p == 'V') ? 1U : 0U;
      if (result.has_speed != 0U)
      {
        if (*p++ != 'V' || !decimal(&p, &result.speeds_rad_s[i])) return 0;
      }
#endif
    }
    if (*p != '\0') return 0;
  }
  else if (data[0] == 'V')
  {
    const char *p = data + 1;
    result.kind = MOTOR_COMMAND_VELOCITY;
    for (uint8_t i = 0U; i < MOTOR_COMMAND_AXIS_COUNT; i++)
      if (*p++ != labels[i] || !decimal(&p, &result.values[i])) return 0;
    if (*p != '\0') return 0;
  }
  else return 0;
  *command = result;
  return 1;
}

MotorParseResult MotorCommand_Feed(MotorCommandParser *parser, uint8_t byte,
                                  MotorCommand *command)
{
  /* A lone Z remains ignorable unless the next byte starts ZERO. */
  if (parser->length == 1U && parser->discard == 0U && parser->data[0] == 'Z' &&
      byte != 'E' && byte != 'Z')
    MotorCommand_Reset(parser);
  if (byte == 'Z' && parser->length == 0U && parser->discard == 0U)
  {
    parser->data[parser->length++] = 'Z';
    return MOTOR_PARSE_NONE;
  }
  if (byte == 'Z' || byte == '\r' || byte == '\n')
  {
    if (parser->length == 0U && parser->discard == 0U) return MOTOR_PARSE_NONE;
    int zero_prefix = parser->length != 0U && parser->data[0] == 'Z';
    if (zero_prefix && parser->length == 1U && parser->discard == 0U) return MOTOR_PARSE_NONE;
    parser->data[parser->length] = '\0';
    int valid = (byte == 'Z' || zero_prefix) && parser->discard == 0U && parse(parser->data, command);
    MotorCommand_Reset(parser);
    return valid ? MOTOR_PARSE_READY : MOTOR_PARSE_ERROR;
  }
  if (parser->discard != 0U) return MOTOR_PARSE_NONE;
  if (byte < 0x21U || byte > 0x7eU || parser->length >= sizeof(parser->data) - 1U)
    parser->discard = 1U;
  else parser->data[parser->length++] = (char)byte;
  return MOTOR_PARSE_NONE;
}
