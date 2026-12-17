#ifndef TELEMETRY_FMT_H
#define TELEMETRY_FMT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void Telemetry_FormatFloat(char *text, size_t capacity, float value, unsigned decimals);
void Telemetry_FormatCenti(char *text, size_t capacity, int32_t centi);
void Telemetry_FormatFaults(uint16_t status, char *text, size_t capacity);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_FMT_H */
