#include "bsp_system.h"
#include "main.h"

void Bsp_InitDebug(void)
{
#if defined(DEBUG)
  /* Keep SWD accessible while the main loop sleeps between SysTick interrupts. */
  HAL_DBGMCU_EnableDBGSleepMode();
#endif
}

uint32_t Bsp_GetTickMs(void)
{
  return HAL_GetTick();
}

void Bsp_DelayMs(uint32_t delay_ms)
{
  HAL_Delay(delay_ms);
}

void Bsp_WaitForInterrupt(void)
{
  __WFI();
}

uint32_t Bsp_CriticalEnter(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

void Bsp_CriticalExit(uint32_t state)
{
  __set_PRIMASK(state);
}

void Bsp_ErrorTrap(void)
{
  Error_Handler();
}
