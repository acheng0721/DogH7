#ifndef USB_TEST_CMSIS_H
#define USB_TEST_CMSIS_H
#include <stdint.h>
#define OTG_FS_IRQn 101
uint32_t NVIC_GetEnableIRQ(int irq);
void NVIC_DisableIRQ(int irq);
void NVIC_EnableIRQ(int irq);
#endif
