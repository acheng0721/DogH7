//用于实现遥测数据格式化功能，包括浮点数、百分数和故障状态的格式化输出。
#include "telemetry_fmt.h"
#include <stdio.h>

void Telemetry_FormatFloat(char *text, size_t capacity, float value, unsigned decimals)
{
  unsigned long scale = (decimals == 2U) ? 100UL : 1000UL;
  long rounded = (long)(value * (float)scale + (value < 0.0f ? -0.5f : 0.5f));
  unsigned long magnitude = (unsigned long)(rounded < 0 ? -rounded : rounded);
  (void)snprintf(text, capacity, "%c%lu.%0*lu", rounded < 0 ? '-' : '+',
                 magnitude / scale, (int)decimals, magnitude % scale);
}

void Telemetry_FormatCenti(char *text, size_t capacity, int32_t centi)
{
  unsigned long mag = (unsigned long)(centi < 0 ? -centi : centi);
  (void)snprintf(text, capacity, "%c%lu.%02lu",
                 centi < 0 ? '-' : '+', mag / 100UL, mag % 100UL);
}

void Telemetry_FormatFaults(uint16_t status, char *text, size_t capacity)
{
  static const struct { uint16_t mask; const char *name; } faults[] = {
    {1U << 1,  "BUS_OVERVOLT"},
    {1U << 2,  "PHASE_OVERCURRENT"},
    {1U << 3,  "WINDING_OVERTEMP"},
    {1U << 4,  "OVERSPEED"},
    {1U << 8,  "STALL"},
    {1U << 10, "DRIVER_OVERTEMP"},
    {1U << 11, "BUS_UNDERVOLT"},
    {1U << 12, "POS_LIMIT"},
    {1U << 13, "CAN_TIMEOUT"}
  };

  size_t used = 0U;
  if (capacity == 0U) return;
  text[0] = '\0';
  for (size_t i = 0U; i < sizeof(faults) / sizeof(faults[0]); i++) {
    if ((status & faults[i].mask) == 0U) continue;
    int n = snprintf(text + used, capacity - used, "%s%s",
                     used == 0U ? "" : "|", faults[i].name);
    if (n < 0 || (size_t)n >= capacity - used) return;
    used += (size_t)n;
  }
  if (used == 0U) {
    (void)snprintf(text, capacity, "NONE");
  }
}
