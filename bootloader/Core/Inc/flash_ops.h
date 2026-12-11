#ifndef FLASH_OPS_H
#define FLASH_OPS_H

#include <stdint.h>

/* STM32L073: flash pages are 128 bytes and erased flash reads 0x00 (not 0xFF).
 * Programming a word and programming a half-page (64 bytes) both take ~3.2 ms,
 * so aligned, empty half-pages are written in one go (16x faster).
 * Image metadata lives separately, at the start of the data EEPROM:
 *   +0 magic number, +4 image size, +8 image CRC32
 * The magic is written last and erased first, so an update interrupted by a
 * power loss leaves the image marked invalid.                              */
#define FLASH_PAGE_BYTES  128U
#define HALF_PAGE_BYTES   64U        /* half-page: 16 words at once, ~3.2 ms */
#define META_ADDR         0x08080000UL      /* DATA_EEPROM_BASE */
#define META_MAGIC        0xB007A991UL

/* The application writes its "enter update mode" request here and resets.
 * The same address and value are defined in the app project's bl_request.h. */
#define REQUEST_ADDR      (META_ADDR + 12U)
#define REQUEST_MAGIC     0x5EB0071EUL

/* Same result as zlib.crc32: crc32_compute(p, n, 0) */
uint32_t crc32_compute(const uint8_t *p, uint32_t n, uint32_t crc);

int      meta_read(uint32_t *size, uint32_t *crc);   /* 1: metadata present */
int      meta_erase(void);                           /* 0: ok               */
int      meta_write(uint32_t size, uint32_t crc);    /* 0: ok               */

int      app_erase(uint32_t size);                   /* 0: ok, -1 flash error */
int      app_write(uint32_t offset, const uint8_t *data, uint32_t n);
                                                     /* 0 ok, -1 flash error, -2 read-back mismatch */
uint32_t app_crc32(uint32_t size);

/* Did the application request an update? If so, clears it and returns 1 (one-shot). */
int      update_request_take(void);

/* Metadata present, size plausible, and CRC32 of the image in flash matches? */
int      image_is_valid(void);

#endif /* FLASH_OPS_H */
