#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include <stddef.h>
#include <stdint.h>
#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* STM32H743 Flash geometry constants (2 MB Dual-Bank, 128 KB sectors, 32-byte flash word). */
#define BSP_FLASH_BASE_ADDR       (0x08000000UL)
#define BSP_FLASH_TOTAL_SIZE      (2UL * 1024UL * 1024UL)
#define BSP_FLASH_SECTOR_SIZE     (128UL * 1024UL)
#define BSP_FLASH_WORD_BYTES      (32UL)

BspStatus Bsp_FlashRead(uint32_t address, void *dst, size_t length);
BspStatus Bsp_FlashEraseSector(uint32_t bank, uint32_t sector);
BspStatus Bsp_FlashProgramWord(uint32_t address, const uint8_t word_32b[BSP_FLASH_WORD_BYTES]);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FLASH_H */
