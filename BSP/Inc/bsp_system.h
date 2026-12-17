#ifndef BSP_SYSTEM_H
#define BSP_SYSTEM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void Bsp_InitDebug(void);
uint32_t Bsp_GetTickMs(void);
void Bsp_DelayMs(uint32_t delay_ms);
void Bsp_WaitForInterrupt(void);
uint32_t Bsp_CriticalEnter(void);
void Bsp_CriticalExit(uint32_t state);
void Bsp_ErrorTrap(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SYSTEM_H */
