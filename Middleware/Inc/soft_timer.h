#ifndef SOFT_TIMER_H
#define SOFT_TIMER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline uint32_t SoftTimer_Elapsed(uint32_t now_ms, uint32_t start_ms)
{
  return (uint32_t)(now_ms - start_ms);
}

static inline int SoftTimer_Due(uint32_t now_ms, uint32_t target_ms)
{
  return ((int32_t)(now_ms - target_ms) >= 0) ? 1 : 0;
}

static inline int SoftTimer_Expired(uint32_t now_ms, uint32_t start_ms, uint32_t duration_ms)
{
  return (SoftTimer_Elapsed(now_ms, start_ms) >= duration_ms) ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* SOFT_TIMER_H */
