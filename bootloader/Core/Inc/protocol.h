#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

/* ---- Memory map --------------------------------------------------------- */
#define APP_ADDR   0x08004000UL
#define APP_END    0x08030000UL
#define APP_MAX    (APP_END - APP_ADDR)
#define RAM_START  0x20000000UL
#define RAM_END    (0x20000000UL + 20U * 1024U)

#define BL_VERSION_MAJOR   1U
#define BL_VERSION_MINOR   5U

/* ---- Frame ---------------------------------------------------------------
 *  SOF(1) | CMD(1) | LENGTH(2, LE) | DATA(0..260) | CRC16(2, LE)
 *  CRC16-CCITT: polynomial 0x1021, init 0xFFFF, over CMD..DATA.
 *  In responses CMD is ACK/NACK and DATA[0] is the command being answered.
 * ------------------------------------------------------------------------ */
#define PKT_SOF        0xA5U
#define PKT_MAX_DATA   260U   /* WRITE: 4-byte offset + 256 bytes = 4 half-pages */

/* Commands (host -> bootloader) */
#define CMD_PING       0x01U
#define CMD_INFO       0x02U
#define CMD_DATA_TEST  0x03U
#define CMD_RUN        0x0FU
#define CMD_ERASE      0x10U   /* DATA: size(4). Erases metadata, then the pages needed   */
#define CMD_WRITE      0x11U   /* DATA: offset(4) + multiple of 4 bytes (up to 256)       */
#define CMD_VERIFY     0x12U   /* DATA: size(4) + crc32(4). Writes metadata on a match    */

/* Response types (bootloader -> host) */
#define RSP_ACK        0x79U
#define RSP_NACK       0x1FU

/* NACK error codes (DATA[1]) */
#define ERR_CRC        0x01U
#define ERR_CMD        0x02U
#define ERR_LENGTH     0x03U
#define ERR_PARTIAL    0x04U
#define ERR_NO_APP     0x05U
#define ERR_ADDRESS    0x06U   /* offset/size outside the area or misaligned          */
#define ERR_FLASH      0x07U   /* erase/program failed or read-back mismatch          */
#define ERR_VERIFY     0x08U   /* CRC32 of the image in flash does not match          */

uint16_t crc16_ccitt(const uint8_t *data, uint32_t n, uint16_t crc);

/* Returns 1 if B1 is pressed or a valid PING arrives within ms. */
int  update_request_wait(uint32_t ms);

/* Serves commands. Returns when RUN arrives and the application is valid,
 * or when no packet arrives for 30 s and the application is valid. */
void update_mode(void);

/* Defined in main.c */
int app_is_valid(void);

#endif /* PROTOCOL_H */
