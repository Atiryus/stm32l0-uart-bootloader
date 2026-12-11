#ifndef BL_REQUEST_H
#define BL_REQUEST_H

/* Returning from the application to the bootloader.
 * While looking for the bootloader, fwupdate.py keeps sending PING packets.
 * When the application sees one on USART1 (Bluetooth) or USART2 (ST-Link),
 * it writes a request to the data EEPROM and resets. The bootloader sees the
 * request, enters update mode without waiting for a PING, and clears it.
 * The address and value must match flash_ops.h in the bootloader.          */
#define BL_REQUEST_ADDR   (0x08080000UL + 12U)
#define BL_REQUEST_MAGIC  0x5EB0071EUL

void bl_request_start(void);  /* once, after MX_USARTx_UART_Init               */
void bl_request_poll(void);   /* in the main loop; on a request it resets (no return) */

#endif /* BL_REQUEST_H */
