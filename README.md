# STM32L0 UART / Bluetooth Bootloader

A custom bootloader for the **STM32L073RZ** (NUCLEO-L073RZ) that updates the application
over UART, either through the ST-Link virtual COM port or wirelessly through an **HC-05
Bluetooth** module. Images are CRC32-verified, updates are safe against power loss, and an
independent watchdog covers both the bootloader and the application.

Written in C on STM32 HAL, with a Python host tool. Tested on hardware.

## Features

- **Own packet protocol** with CRC16 framing, ACK/NACK and error codes
- **CRC32-verified images**: the bootloader never jumps to an image whose CRC does not match
- **Power-loss safe**: image metadata is invalidated before erasing and written only after verification
- **Two transports**: ST-Link VCP (USART2) and HC-05 Bluetooth (USART1); the bootloader locks onto whichever port talks first
- **No reset button needed**: the application recognises the host's PING, requests an update and resets into the bootloader
- **Half-page flash programming** (64 bytes per 3.2 ms operation, run from RAM), about 3-6x faster than word programming
- **Timeout**: update mode returns to a valid application after 30 s of silence
- **IWDG watchdog** started by the bootloader and fed by the application; the reset cause is reported at boot

## Memory map

| Region | Address | Size | Contents |
| --- | --- | --- | --- |
| Bootloader | `0x08000000` | 16 KB | this bootloader |
| Application | `0x08004000` | 176 KB | user application, vector table relocated with `SCB->VTOR` |
| Data EEPROM | `0x08080000` | 16 B used | `+0` magic, `+4` image size, `+8` image CRC32, `+12` update request |

## Boot flow

```mermaid
flowchart TD
    A[Reset] --> B[Start IWDG, report reset cause]
    B --> C{Update request<br/>from application?}
    C -- yes --> U[Update mode]
    C -- no --> D{PING within 500 ms<br/>or B1 pressed?}
    D -- yes --> U
    D -- no --> E{Metadata present and<br/>CRC32 of image matches?}
    E -- yes --> J[Jump to application]
    E -- no --> U
    U -- RUN command --> J
    U -- 30 s without packets<br/>and image valid --> J
```

## Update sequence

```mermaid
sequenceDiagram
    participant H as fwupdate.py
    participant A as Application
    participant B as Bootloader
    H->>A: PING (repeated)
    A->>A: write request to EEPROM, NVIC_SystemReset()
    B->>B: sees request, enters update mode
    H->>B: PING
    B-->>H: ACK
    H->>B: ERASE(size)
    Note over B: metadata erased first,<br/>then pages erased
    B-->>H: ACK
    loop every 256 bytes
        H->>B: WRITE(offset, data)
        B-->>H: ACK
    end
    H->>B: VERIFY(size, CRC32)
    Note over B: CRC32 over flash,<br/>metadata written on match
    B-->>H: ACK
    H->>B: RUN
    B->>A: jump
```

## Protocol

Every frame:

```
SOF (0xA5) | CMD (1) | LENGTH (2, LE) | DATA (0..260) | CRC16 (2, LE)
```

CRC16-CCITT (polynomial `0x1021`, init `0xFFFF`) over CMD..DATA. Responses use `0x79` (ACK) or
`0x1F` (NACK) in place of CMD; the first data byte is the command being answered.

| Command | Code | Data | Effect |
| --- | --- | --- | --- |
| PING | `0x01` | - | liveness check |
| INFO | `0x02` | - | version, app address/size, max packet, image status |
| DATA_TEST | `0x03` | any | echoes the length (protocol self-test) |
| RUN | `0x0F` | - | starts the application if valid |
| ERASE | `0x10` | size (4) | invalidates metadata, erases the pages needed |
| WRITE | `0x11` | offset (4) + up to 256 bytes | programs flash, reads back |
| VERIFY | `0x12` | size (4) + CRC32 (4) | checks CRC32 over flash, writes metadata |

NACK codes: `1` CRC, `2` unknown command, `3` length, `4` partial packet, `5` no valid
application, `6` address out of range, `7` flash error, `8` CRC32 mismatch.

## Performance

Same 18.6 KB image, measured on the board:

| Link | Word programming | Half-page programming |
| --- | --- | --- |
| ST-Link VCP (115200 baud) | ~18 s (estimated from 1.0 KB/s) | 3.1 s (6.0 KB/s) |
| HC-05 Bluetooth (115200 baud) | 21.7 s (0.8 KB/s) | 7.5 s (2.4 KB/s) |

With half-page programming, flash is no longer the bottleneck. Over Bluetooth the limit is
the round-trip latency of waiting for each ACK.

## Hardware

- NUCLEO-L073RZ
- HC-05 module (configured with `AT+UART=115200,0,0`)

| HC-05 | NUCLEO-L073RZ |
| --- | --- |
| VCC | 5V |
| GND | GND |
| TXD | PA10 (D2), USART1_RX |
| RXD | PA9 (D8), USART1_TX |

## Repository layout

```
bootloader/   STM32CubeIDE project, linked at 0x08000000 (16 KB)
  Core/Src/protocol.c    packet handling, port selection, commands, timeout
  Core/Src/flash_ops.c   erase/program (half-page), CRC32, EEPROM metadata
  Core/Inc/watchdog.h    IWDG start/feed (shared with the app)
app/          example application, linked at 0x08004000
  Core/Src/bl_request.c  detects PING, requests update, resets
tools/
  fwupdate.py            host tool (Python 3, pyserial)
```

## Building

1. Open both projects in STM32CubeIDE.
2. Bootloader: build with `-Os` so it fits in 16 KB, then flash with **Run**.
3. Application: enable *Project Properties → C/C++ Build → Settings → MCU Post build outputs →
   Convert to binary file (-O binary)* and build. Load it with `fwupdate.py`, not with the IDE,
   because the IDE does not update the image metadata.

An application for this bootloader must:

- be linked at `0x08004000` and set `SCB->VTOR = 0x08004000` before enabling interrupts,
- call `watchdog_feed()` regularly (the IWDG keeps running after the jump),
- optionally include `bl_request.c` so updates work without pressing reset.

## Usage

```
pip install pyserial

python tools/fwupdate.py COM6 info
python tools/fwupdate.py COM6 flash app/Debug/app.bin
python tools/fwupdate.py COM6 corrupt-test app/Debug/app.bin   # a corrupted image must be rejected
python tools/fwupdate.py COM6 test                             # protocol self-test
```

## Design notes

- **Erased flash reads `0x00` on STM32L0**, not `0xFF`, and programming a non-zero word fails
  with `NOTZEROERR`. WRITE skips words that already hold the target value, so the host can
  safely re-send a packet after a line error.
- **Half-page programming** writes 16 words in one 3.2 ms operation. HAL runs it from RAM
  (`.RamFunc`) with interrupts disabled; the source buffer must be in RAM and word-aligned.
  WRITE packets carry 256 bytes so they line up with half-page boundaries.
- **Power-loss safety** comes from ordering: ERASE clears the metadata magic first, VERIFY writes
  it last. Any interruption in between leaves the bootloader in update mode.
- **Watchdog timing**: prescaler /64, reload 4095, about 7.1 s at a typical LSI and 4.7 s at the
  fastest. Erasing the whole application area takes about 4.6 s, so erasing is done page by page
  with a feed in between. The IWDG is frozen while a debugger halts the CPU.
- **Port selection**: both UARTs are polled with a zero timeout until a SOF arrives; the
  bootloader locks onto that port after the first valid packet and undoes the choice if the
  packet was noise.
