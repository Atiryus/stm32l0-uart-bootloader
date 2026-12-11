#include <stdio.h>
#include "main.h"
#include "bl_request.h"

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

/* PING packet: SOF, CMD=0x01, LENGTH=0, CRC16-CCITT(01 00 00) = 0xFBAC */
static const uint8_t ping[6] = { 0xA5, 0x01, 0x00, 0x00, 0xAC, 0xFB };

typedef struct {
  UART_HandleTypeDef *h;
  uint8_t byte;      /* one-byte buffer filled by the interrupt */
  uint8_t matched;   /* how many bytes of ping[] matched so far */
} listener_t;

static listener_t listeners[2] = { { &huart1, 0, 0 }, { &huart2, 0, 0 } };
static volatile uint8_t requested;

static void listen(listener_t *l)
{
  (void)HAL_UART_Receive_IT(l->h, &l->byte, 1);
}

void bl_request_start(void)
{
  listen(&listeners[0]);
  listen(&listeners[1]);
}

static listener_t *find(UART_HandleTypeDef *h)
{
  for (int i = 0; i < 2; i++) if (listeners[i].h == h) return &listeners[i];
  return 0;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
  listener_t *l = find(h);
  if (!l) return;

  if (l->byte == ping[l->matched]) {
    if (++l->matched == sizeof ping) { requested = 1; l->matched = 0; }
  } else {
    l->matched = (l->byte == ping[0]) ? 1U : 0U;
  }
  listen(l);
}

/* On overrun (ORE) or framing errors HAL stops receiving; restart it. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
  listener_t *l = find(h);
  if (!l) return;
  l->matched = 0;
  listen(l);
}

void bl_request_poll(void)
{
  if (!requested) return;

  printf("Update request received, returning to bootloader\r\n");

  HAL_FLASHEx_DATAEEPROM_Unlock();
  HAL_FLASHEx_DATAEEPROM_Program(FLASH_TYPEPROGRAMDATA_WORD, BL_REQUEST_ADDR, BL_REQUEST_MAGIC);
  HAL_FLASHEx_DATAEEPROM_Lock();

  NVIC_SystemReset();
}
