#include <stdio.h>
#include "main.h"
#include "protocol.h"
#include "flash_ops.h"
#include "watchdog.h"

/* If no packet arrives for this long and a valid application exists, return to it. */
#ifndef UPDATE_TIMEOUT_MS
#define UPDATE_TIMEOUT_MS  30000U
#endif

extern UART_HandleTypeDef huart1;   /* HC-05 Bluetooth (PA9/PA10) */
extern UART_HandleTypeDef huart2;   /* ST-Link virtual COM port   */

/* Both ports are listened to; the port the first valid packet arrives on is
 * locked in and all responses go out there. If a bad packet arrives before
 * the lock (e.g. line noise), the selection is undone. */
static UART_HandleTypeDef *const ports[] = { &huart2, &huart1 };
#define PORT_COUNT  (sizeof ports / sizeof ports[0])
static UART_HandleTypeDef *active = &huart2;
static int locked;

#define BYTE_TIMEOUT_MS  50U   /* max gap between two bytes inside a packet */

typedef enum { RX_OK = 0, RX_NONE, RX_CRC, RX_LENGTH, RX_PARTIAL } rx_result_t;

static uint8_t  rx_data[PKT_MAX_DATA];
static uint32_t erased_size;       /* area erased by ERASE (page-rounded); WRITE may not go past it */
static uint8_t  tx_frame[1U + 3U + PKT_MAX_DATA + 2U];

uint16_t crc16_ccitt(const uint8_t *data, uint32_t n, uint16_t crc)
{
  while (n--) {
    crc ^= (uint16_t)((uint16_t)(*data++) << 8);
    for (int i = 0; i < 8; i++) {
      crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static int byte_rx(uint8_t *b, uint32_t ms)
{
  return HAL_UART_Receive(active, b, 1, ms) == HAL_OK;
}

/* Waits up to ms for SOF. When not locked, polls both ports in turn
 * (timeout 0 = no wait) and makes the port that delivered SOF active. */
static int sof_wait(uint32_t ms)
{
  uint8_t b;
  uint32_t t0 = HAL_GetTick();

  for (;;) {
    uint32_t elapsed = HAL_GetTick() - t0;
    if (elapsed >= ms) return 0;

    if (locked) {
      if (byte_rx(&b, ms - elapsed) && b == PKT_SOF) return 1;
    } else {
      watchdog_feed();
      for (uint32_t i = 0; i < PORT_COUNT; i++) {
        if (HAL_UART_Receive(ports[i], &b, 1, 0) == HAL_OK && b == PKT_SOF) {
          active = ports[i];
          return 1;
        }
      }
    }
  }
}

/* Discards incoming bytes until the line is quiet for 50 ms (rest of a bad packet). */
static void line_flush(void)
{
  uint8_t b;
  while (byte_rx(&b, BYTE_TIMEOUT_MS)) {}
}

/* Waits up to sof_ms for SOF, then receives the rest with 50 ms per byte. */
static rx_result_t packet_rx(uint8_t *cmd, uint16_t *len, uint32_t sof_ms)
{
  uint8_t hdr[3], crc_b[2];

  *cmd = 0xFFU;
  *len = 0U;
  for (uint32_t i = 0; i < PORT_COUNT; i++) __HAL_UART_CLEAR_OREFLAG(ports[i]);

  /* look for SOF, dropping anything before it */
  if (!sof_wait(sof_ms)) return RX_NONE;

  for (int i = 0; i < 3; i++) {
    if (!byte_rx(&hdr[i], BYTE_TIMEOUT_MS)) return RX_PARTIAL;
  }
  *cmd = hdr[0];
  *len = (uint16_t)(hdr[1] | (hdr[2] << 8));
  if (*len > PKT_MAX_DATA) return RX_LENGTH;

  for (uint16_t i = 0; i < *len; i++) {
    if (!byte_rx(&rx_data[i], BYTE_TIMEOUT_MS)) return RX_PARTIAL;
  }
  for (int i = 0; i < 2; i++) {
    if (!byte_rx(&crc_b[i], BYTE_TIMEOUT_MS)) return RX_PARTIAL;
  }

  uint16_t crc = crc16_ccitt(hdr, 3U, 0xFFFFU);
  crc = crc16_ccitt(rx_data, *len, crc);
  if (crc != (uint16_t)(crc_b[0] | (crc_b[1] << 8))) return RX_CRC;

  return RX_OK;
}

static void response_tx(uint8_t type, uint8_t cmd, const uint8_t *data, uint16_t n)
{
  uint16_t len = (uint16_t)(n + 1U);          /* +1: the command being answered */

  tx_frame[0] = PKT_SOF;
  tx_frame[1] = type;
  tx_frame[2] = (uint8_t)(len & 0xFFU);
  tx_frame[3] = (uint8_t)(len >> 8);
  tx_frame[4] = cmd;
  for (uint16_t i = 0; i < n; i++) tx_frame[5U + i] = data[i];

  uint16_t crc = crc16_ccitt(&tx_frame[1], 3U + len, 0xFFFFU);
  tx_frame[4U + len] = (uint8_t)(crc & 0xFFU);
  tx_frame[5U + len] = (uint8_t)(crc >> 8);

  HAL_UART_Transmit(active, tx_frame, (uint16_t)(6U + len), 100U);
}

static void ack(uint8_t cmd, const uint8_t *data, uint16_t n)
{
  response_tx(RSP_ACK, cmd, data, n);
}

static void nack(uint8_t cmd, uint8_t err)
{
  response_tx(RSP_NACK, cmd, &err, 1U);
}

static void le32_put(uint8_t *p, uint32_t d)
{
  p[0] = (uint8_t)d; p[1] = (uint8_t)(d >> 8); p[2] = (uint8_t)(d >> 16); p[3] = (uint8_t)(d >> 24);
}

static uint32_t le32_get(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void cmd_erase(uint16_t n)
{
  if (n != 4U) { nack(CMD_ERASE, ERR_LENGTH); return; }
  uint32_t size = le32_get(rx_data);
  if (size == 0U || size > APP_MAX) { nack(CMD_ERASE, ERR_ADDRESS); return; }

  erased_size = 0U;
  /* Metadata first: from here on, even after a power loss the bootloader
   * will not jump to an old or half-written image. */
  if (meta_erase() != 0 || app_erase(size) != 0) { nack(CMD_ERASE, ERR_FLASH); return; }

  erased_size = ((size + FLASH_PAGE_BYTES - 1U) / FLASH_PAGE_BYTES) * FLASH_PAGE_BYTES;
  ack(CMD_ERASE, 0, 0U);
}

static void cmd_write(uint16_t n)
{
  if (n < 8U || ((n - 4U) & 3U) != 0U) { nack(CMD_WRITE, ERR_LENGTH); return; }
  uint32_t offset = le32_get(rx_data);
  uint32_t count  = (uint32_t)n - 4U;
  if ((offset & 3U) != 0U || offset > erased_size || count > erased_size - offset) {
    nack(CMD_WRITE, ERR_ADDRESS);
    return;
  }

  if (app_write(offset, &rx_data[4], count) != 0) { nack(CMD_WRITE, ERR_FLASH); return; }
  ack(CMD_WRITE, 0, 0U);
}

static void cmd_verify(uint16_t n)
{
  if (n != 8U) { nack(CMD_VERIFY, ERR_LENGTH); return; }
  uint32_t size = le32_get(rx_data);
  uint32_t crc  = le32_get(&rx_data[4]);
  if (size < 8U || size > erased_size) { nack(CMD_VERIFY, ERR_ADDRESS); return; }

  if (app_crc32(size) != crc)     { nack(CMD_VERIFY, ERR_VERIFY); return; }
  if (meta_write(size, crc) != 0) { nack(CMD_VERIFY, ERR_FLASH);  return; }

  uint8_t b[1] = { (uint8_t)app_is_valid() };   /* is the vector table plausible too */
  ack(CMD_VERIFY, b, 1U);
}

int update_request_wait(uint32_t ms)
{
  uint8_t  k;
  uint16_t n;

  if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET) return 1;  /* B1 pressed */

  uint32_t t0 = HAL_GetTick();
  for (;;) {
    uint32_t elapsed = HAL_GetTick() - t0;
    if (elapsed >= ms) return 0;
    rx_result_t r = packet_rx(&k, &n, ms - elapsed);
    if (r == RX_OK && k == CMD_PING) {
      locked = 1;
      ack(CMD_PING, 0, 0U);
      return 1;
    }
    if (r != RX_NONE && !locked) line_flush();
  }
}

void update_mode(void)
{
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);  /* LED solid = update mode */

  uint32_t last_traffic = HAL_GetTick();

  for (;;) {
    uint8_t  k;
    uint16_t n;

    watchdog_feed();
    rx_result_t r = packet_rx(&k, &n, 1000U);

    if (r == RX_NONE) {
      if (HAL_GetTick() - last_traffic >= UPDATE_TIMEOUT_MS) {
        if (app_is_valid()) {
          printf("Update mode timed out, returning to application\r\n");
          return;                      /* main performs the jump */
        }
        last_traffic = HAL_GetTick();  /* no / partial application: keep waiting */
      }
      continue;
    }
    last_traffic = HAL_GetTick();

    switch (r) {
      case RX_NONE:     continue;
      case RX_CRC:      line_flush(); nack(k, ERR_CRC);    break;
      case RX_LENGTH:   line_flush(); nack(k, ERR_LENGTH); break;
      case RX_PARTIAL:  nack(k, ERR_PARTIAL);              break;
      case RX_OK:       break;
    }
    if (r != RX_OK) {
      if (!locked) active = &huart2;   /* may be noise, undo the selection */
      continue;
    }
    locked = 1;

    switch (k) {
      case CMD_PING:
        ack(k, 0, 0U);
        break;

      case CMD_INFO: {
        uint8_t b[21];
        uint32_t m_size = 0U, m_crc = 0U;
        b[0] = BL_VERSION_MAJOR;
        b[1] = BL_VERSION_MINOR;
        le32_put(&b[2], APP_ADDR);
        le32_put(&b[6], APP_MAX);
        b[10] = (uint8_t)(PKT_MAX_DATA & 0xFFU);
        b[11] = (uint8_t)(PKT_MAX_DATA >> 8);
        b[12] = (uint8_t)app_is_valid();
        (void)meta_read(&m_size, &m_crc);      /* stays 0 if there is no metadata */
        le32_put(&b[13], m_size);
        le32_put(&b[17], m_crc);
        ack(k, b, sizeof b);
        break;
      }

      case CMD_DATA_TEST: {            /* echo the received length */
        uint8_t b[2] = { (uint8_t)(n & 0xFFU), (uint8_t)(n >> 8) };
        ack(k, b, 2U);
        break;
      }

      case CMD_ERASE:   cmd_erase(n);  break;
      case CMD_WRITE:   cmd_write(n);  break;
      case CMD_VERIFY:  cmd_verify(n); break;

      case CMD_RUN:
        if (app_is_valid()) {
          ack(k, 0, 0U);
          return;                      /* main performs the jump */
        }
        nack(k, ERR_NO_APP);
        break;

      default:
        nack(k, ERR_CMD);
        break;
    }
  }
}
