#include "flash_config.h"
#include "stm32h5xx_hal.h"
#include <string.h>

static uint32_t calculateChecksum(const FlashConfigData* cfg) {
  const uint32_t* p = reinterpret_cast<const uint32_t*>(cfg);
  size_t words = (sizeof(FlashConfigData) - sizeof(uint32_t)) / sizeof(uint32_t);
  uint32_t sum = 0x55AA55AA;
  for (size_t i = 0; i < words; ++i) {
    sum ^= p[i];
    sum = (sum << 3) | (sum >> 29);
  }
  return sum;
}

bool flashConfigLoad(FlashConfigData &cfg) {
  const FlashConfigData* flash_ptr = reinterpret_cast<const FlashConfigData*>(FLASH_CONFIG_SECTOR_ADDR);

  if (flash_ptr->magic != FLASH_CONFIG_MAGIC || flash_ptr->version != FLASH_CONFIG_VERSION) {
    return false;
  }

  uint32_t expected_cs = calculateChecksum(flash_ptr);
  if (flash_ptr->checksum != expected_cs) {
    return false;
  }

  memcpy(&cfg, flash_ptr, sizeof(FlashConfigData));
  return true;
}

bool flashConfigSave(const FlashConfigData &cfg_in) {
  FlashConfigData cfg = cfg_in;
  cfg.magic = FLASH_CONFIG_MAGIC;
  cfg.version = FLASH_CONFIG_VERSION;
  cfg.checksum = calculateChecksum(&cfg);

  __disable_irq();

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

  FLASH_EraseInitTypeDef erase;
  erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase.Banks = FLASH_BANK_2;
  erase.Sector = FLASH_SECTOR_7; // Sector 7 of Bank 2 is 0x0801E000 (top 8 KB)
  erase.NbSectors = 1;

  uint32_t sector_error = 0;
  HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &sector_error);
  if (status != HAL_OK) {
    HAL_FLASH_Lock();
    __enable_irq();
    return false;
  }

  // Program 16-byte quadwords
  uint32_t addr = FLASH_CONFIG_SECTOR_ADDR;
  const uint32_t* src = reinterpret_cast<const uint32_t*>(&cfg);
  size_t num_quadwords = sizeof(FlashConfigData) / 16;

  for (size_t i = 0; i < num_quadwords; ++i) {
    status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, addr + (i * 16), (uint32_t)(src + (i * 4)));
    if (status != HAL_OK) {
      HAL_FLASH_Lock();
      __enable_irq();
      return false;
    }
  }

  HAL_FLASH_Lock();
  __enable_irq();

  // Verify
  const FlashConfigData* flash_ptr = reinterpret_cast<const FlashConfigData*>(FLASH_CONFIG_SECTOR_ADDR);
  return (flash_ptr->checksum == cfg.checksum);
}

bool flashConfigErase() {
  __disable_irq();

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

  FLASH_EraseInitTypeDef erase;
  erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase.Banks = FLASH_BANK_2;
  erase.Sector = FLASH_SECTOR_7; // Sector 7 of Bank 2 is 0x0801E000 (top 8 KB)
  erase.NbSectors = 1;

  uint32_t sector_error = 0;
  HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &sector_error);

  HAL_FLASH_Lock();
  __enable_irq();

  return (status == HAL_OK);
}
