#include "main.h"
#include "protocol.h"
#include "flash_ops.h"
#include "watchdog.h"

/* ---- CRC32 (IEEE, same as zlib), 16-entry table ------------------------- */
static const uint32_t crc_table[16] = {
  0x00000000UL, 0x1DB71064UL, 0x3B6E20C8UL, 0x26D930ACUL,
  0x76DC4190UL, 0x6B6B51F4UL, 0x4DB26158UL, 0x5005713CUL,
  0xEDB88320UL, 0xF00F9344UL, 0xD6D6A3E8UL, 0xCB61B38CUL,
  0x9B64C2B0UL, 0x86D3D2D4UL, 0xA00AE278UL, 0xBDBDF21CUL
};

uint32_t crc32_compute(const uint8_t *p, uint32_t n, uint32_t crc)
{
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    crc = (crc >> 4) ^ crc_table[crc & 0x0FU];
    crc = (crc >> 4) ^ crc_table[crc & 0x0FU];
  }
  return ~crc;
}

/* ---- Metadata (data EEPROM) --------------------------------------------- */
static volatile const uint32_t *const meta = (volatile const uint32_t *)META_ADDR;

int meta_read(uint32_t *size, uint32_t *crc)
{
  if (meta[0] != META_MAGIC) return 0;
  *size = meta[1];
  *crc  = meta[2];
  return 1;
}

static int eeprom_word_write(uint32_t addr, uint32_t value)
{
  return HAL_FLASHEx_DATAEEPROM_Program(FLASH_TYPEPROGRAMDATA_WORD, addr, value) == HAL_OK;
}

int meta_erase(void)
{
  HAL_FLASHEx_DATAEEPROM_Unlock();
  int ok = eeprom_word_write(META_ADDR, 0U);          /* magic first */
  HAL_FLASHEx_DATAEEPROM_Lock();
  return (ok && meta[0] == 0U) ? 0 : -1;
}

int meta_write(uint32_t size, uint32_t crc)
{
  HAL_FLASHEx_DATAEEPROM_Unlock();
  int ok = eeprom_word_write(META_ADDR + 4U, size)
        && eeprom_word_write(META_ADDR + 8U, crc)
        && eeprom_word_write(META_ADDR,      META_MAGIC);   /* magic last */
  HAL_FLASHEx_DATAEEPROM_Lock();
  if (!ok) return -1;
  return (meta[0] == META_MAGIC && meta[1] == size && meta[2] == crc) ? 0 : -1;
}

int update_request_take(void)
{
  if (*(volatile const uint32_t *)REQUEST_ADDR != REQUEST_MAGIC) return 0;
  HAL_FLASHEx_DATAEEPROM_Unlock();
  (void)eeprom_word_write(REQUEST_ADDR, 0U);
  HAL_FLASHEx_DATAEEPROM_Lock();
  return 1;
}

/* ---- Application area (program flash) ----------------------------------- */
static void flash_flags_clear(void)
{
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                         FLASH_FLAG_SIZERR | FLASH_FLAG_OPTVERR | FLASH_FLAG_RDERR |
                         FLASH_FLAG_FWWERR | FLASH_FLAG_NOTZEROERR);
}

int app_erase(uint32_t size)
{
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t bad_page = 0;
  uint32_t page_count = (size + FLASH_PAGE_BYTES - 1U) / FLASH_PAGE_BYTES;
  HAL_StatusTypeDef r = HAL_OK;

  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.NbPages   = 1U;

  /* Erase page by page: the whole 176 KB takes ~4.5 s, so feed the watchdog in between */
  HAL_FLASH_Unlock();
  flash_flags_clear();
  for (uint32_t i = 0; i < page_count && r == HAL_OK; i++) {
    watchdog_feed();
    erase.PageAddress = APP_ADDR + i * FLASH_PAGE_BYTES;
    r = HAL_FLASHEx_Erase(&erase, &bad_page);
  }
  HAL_FLASH_Lock();
  return (r == HAL_OK) ? 0 : -1;
}

static uint32_t le32(const uint8_t *p)
{
  /* Cortex-M0+ faults on unaligned loads, so build the word byte by byte */
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Single word. An erased word is already 0; if the same value is already there
 * (a re-sent packet) leave it alone. On L0, writing a non-zero word fails with NOTZEROERR. */
static int word_write(uint32_t addr, uint32_t w)
{
  uint32_t current = *(volatile uint32_t *)(uintptr_t)addr;

  if (current == w) return 0;
  if (current != 0U) return -2;
  if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, w) != HAL_OK) return -1;
  return (*(volatile uint32_t *)(uintptr_t)addr == w) ? 0 : -2;
}

/* HAL_FLASHEx_HalfPageProgram runs from RAM (.RamFunc) and writes 16 words
 * with interrupts disabled. The source buffer must be in RAM and word-aligned. */
static uint32_t half_page[HALF_PAGE_BYTES / 4U];

/* 1: half-page path was taken, 0: must be written word by word (target not empty) */
static int half_page_write(uint32_t addr, const uint8_t *data, int *result)
{
  volatile const uint32_t *target = (volatile const uint32_t *)(uintptr_t)addr;
  uint32_t any = 0U;

  for (uint32_t k = 0; k < HALF_PAGE_BYTES / 4U; k++) {
    if (target[k] != 0U) return 0;          /* re-sent packet: leave it to the word path */
    half_page[k] = le32(&data[4U * k]);
    any |= half_page[k];
  }

  *result = 0;
  if (any == 0U) return 1;                  /* all zero: that is the erased state already */

  if (HAL_FLASHEx_HalfPageProgram(addr, half_page) != HAL_OK) { *result = -1; return 1; }
  for (uint32_t k = 0; k < HALF_PAGE_BYTES / 4U; k++) {
    if (target[k] != half_page[k]) { *result = -2; return 1; }
  }
  return 1;
}

int app_write(uint32_t offset, const uint8_t *data, uint32_t n)
{
  int result = 0;
  uint32_t i = 0;

  watchdog_feed();
  HAL_FLASH_Unlock();
  flash_flags_clear();

  while (i < n && result == 0) {
    uint32_t addr = (uint32_t)(APP_ADDR + offset + i);

    if ((addr % HALF_PAGE_BYTES) == 0U && n - i >= HALF_PAGE_BYTES &&
        half_page_write(addr, &data[i], &result)) {
      i += HALF_PAGE_BYTES;
      continue;
    }
    result = word_write(addr, le32(&data[i]));
    i += 4U;
  }

  HAL_FLASH_Lock();
  return result;
}

uint32_t app_crc32(uint32_t size)
{
  return crc32_compute((const uint8_t *)APP_ADDR, size, 0U);
}

int image_is_valid(void)
{
  uint32_t size, crc;

  if (!meta_read(&size, &crc))         return 0;
  if (size < 8U || size > APP_MAX)     return 0;
  return app_crc32(size) == crc;
}
