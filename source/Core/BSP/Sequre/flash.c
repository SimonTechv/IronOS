/*
 * flash.c
 *
 *  Created on: 29 May 2020
 *      Author: Ralim
 */

#include "BSP.h"
#include "BSP_Flash.h"
#include "stm32f1xx_hal.h"
#include "string.h"

#ifdef SETTINGS_FLASH_CAPACITY_CHECK
_Static_assert(FLASH_PAGE_SIZE == S20_FLASH_PAGE_BYTES, "S20 settings require 1 KiB erase pages");
_Static_assert((SETTINGS_START_PAGE - FLASH_BASE) % FLASH_PAGE_SIZE == 0, "Settings address must be page-aligned");

bool flash_settings_page_available(void) {
  const uint16_t flashKiB = *(const volatile uint16_t *)FLASH_SIZE_DATA_REGISTER;
  // Refuse erased/invalid capacity registers and ensure the entire erase page is backed by flash.
  const uint32_t capacity = (uint32_t)flashKiB * 1024U;
  const uint32_t settingsEnd = SETTINGS_START_PAGE - FLASH_BASE + FLASH_PAGE_SIZE;
  return capacity <= FLASH_BANK1_END - FLASH_BASE + 1U && capacity >= settingsEnd;
}
#endif

void flash_save_buffer(const uint8_t *buffer, const uint16_t length) {
  if (length == 0 || length > FLASH_PAGE_SIZE) {
    return;
  }
#ifdef SETTINGS_FLASH_CAPACITY_CHECK
  if (!flash_settings_page_available()) {
    return;
  }
#endif

  resetWatchdog();
  if (HAL_FLASH_Unlock() != HAL_OK) {
    return;
  }
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_WRPERR | FLASH_FLAG_PGERR);

  FLASH_EraseInitTypeDef erase = {
      .TypeErase = FLASH_TYPEERASE_PAGES,
      .Banks = FLASH_BANK_1,
      .PageAddress = SETTINGS_START_PAGE,
      .NbPages = 1,
  };
  uint32_t failingAddress;
  if (HAL_FLASHEx_Erase(&erase, &failingAddress) == HAL_OK) {
    for (uint16_t offset = 0; offset < length; offset += 2) {
      const uint16_t highByte = offset + 1 < length ? buffer[offset + 1] : UINT8_MAX;
      const uint16_t halfword = buffer[offset] | (highByte << 8);
      resetWatchdog();
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, SETTINGS_START_PAGE + offset, halfword) != HAL_OK) {
        break;
      }
    }
  }
  HAL_FLASH_Lock();
}

void flash_read_buffer(uint8_t *buffer, const uint16_t length) {
#ifdef SETTINGS_FLASH_CAPACITY_CHECK
  if (!flash_settings_page_available()) {
    memset(buffer, 0xFF, length);
    return;
  }
#endif
  memcpy(buffer, (const void *)SETTINGS_START_PAGE, length);
}
