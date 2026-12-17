#include "bsp_flash.h"
#include "main.h"
#include <string.h>

static int is_valid_range(uint32_t address, size_t length)
{
  if (length == 0U) {
    return 1;
  }
  if (address < BSP_FLASH_BASE_ADDR) {
    return 0;
  }
  uint32_t offset = address - BSP_FLASH_BASE_ADDR;
  return (offset <= BSP_FLASH_TOTAL_SIZE) && (length <= (BSP_FLASH_TOTAL_SIZE - offset));
}

BspStatus Bsp_FlashRead(uint32_t address, void *dst, size_t length)
{
  if (dst == NULL || !is_valid_range(address, length)) {
    return BSP_INVALID_PARAM;
  }
  memcpy(dst, (const void *)(uintptr_t)address, length);
  return BSP_OK;
}

BspStatus Bsp_FlashEraseSector(uint32_t bank, uint32_t sector)
{
  if ((bank != FLASH_BANK_1 && bank != FLASH_BANK_2) || sector >= 8U) {
    return BSP_INVALID_PARAM;
  }

  FLASH_EraseInitTypeDef erase = {0};
  uint32_t sector_error = 0U;
  erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
  erase.Banks        = bank;
  erase.Sector       = sector;
  erase.NbSectors    = 1U;
  erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

  if (HAL_FLASH_Unlock() != HAL_OK) {
    return BSP_ERROR;
  }
  HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &sector_error);
  (void)HAL_FLASH_Lock();
  return (st == HAL_OK && sector_error == 0xFFFFFFFFUL) ? BSP_OK : BSP_ERROR;
}

BspStatus Bsp_FlashProgramWord(uint32_t address, const uint8_t word_32b[BSP_FLASH_WORD_BYTES])
{
  if (word_32b == NULL || (address & (BSP_FLASH_WORD_BYTES - 1UL)) != 0UL ||
      !is_valid_range(address, BSP_FLASH_WORD_BYTES)) {
    return BSP_INVALID_PARAM;
  }

  uint32_t aligned_buf[BSP_FLASH_WORD_BYTES / sizeof(uint32_t)];
  memcpy(aligned_buf, word_32b, BSP_FLASH_WORD_BYTES);

  if (HAL_FLASH_Unlock() != HAL_OK) {
    return BSP_ERROR;
  }
  HAL_StatusTypeDef st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                                           address,
                                           (uint32_t)(uintptr_t)aligned_buf);
  (void)HAL_FLASH_Lock();
  return (st == HAL_OK) ? BSP_OK : BSP_ERROR;
}
