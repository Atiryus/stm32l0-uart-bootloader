#!/usr/bin/env python3
"""Host tool for the STM32L073 UART/Bluetooth bootloader.

Usage:
    python fwupdate.py COM5 ping
    python fwupdate.py COM5 info
    python fwupdate.py COM5 test                  # protocol self-test
    python fwupdate.py COM5 run                   # start the application
    python fwupdate.py COM5 flash app.bin         # erase, write, verify, run
    python fwupdate.py COM5 corrupt-test app.bin  # is a corrupted image rejected?

The port can be the ST-Link virtual COM port (cable) or the outgoing
Bluetooth COM port Windows creates after pairing the HC-05; the protocol is
the same on both.

While looking for the bootloader the tool keeps sending PING. An application
built with bl_request.c resets itself when it sees a PING and the bootloader
enters update mode directly, so no reset button is needed. Without
bl_request, press reset (or hold B1 while resetting) to get the same effect.
"""

import argparse
import binascii
import os
import random
import struct
import sys
import time
import zlib

import serial

SOF = 0xA5
ACK = 0x79
NACK = 0x1F

CMD_PING = 0x01
CMD_INFO = 0x02
CMD_DATA_TEST = 0x03
CMD_RUN = 0x0F
CMD_ERASE = 0x10
CMD_WRITE = 0x11
CMD_VERIFY = 0x12

ERR_CRC = 0x01
ERR_CMD = 0x02
ERR_LENGTH = 0x03
ERR_PARTIAL = 0x04
ERR_NO_APP = 0x05
ERR_ADDRESS = 0x06
ERR_FLASH = 0x07
ERR_VERIFY = 0x08

TEST_MAX_DATA = 256   # largest packet used by the test command
RESPONSE_MAX = 300    # upper bound for a response length
HALF_PAGE = 64        # L0 half-page; WRITE packets that are multiples of this take the fast path

# On L0 a word (4 B) write, a half-page (64 B) write and a page (128 B) erase each take ~3.2 ms.
ERASE_TIMEOUT = 20.0   # all 176 KB takes ~5 s
WRITE_TIMEOUT = 2.0
VERIFY_TIMEOUT = 3.0

ERRORS = {
    ERR_CRC: "CRC error",
    ERR_CMD: "unknown command",
    ERR_LENGTH: "length error",
    ERR_PARTIAL: "partial packet (timeout)",
    ERR_NO_APP: "no valid application",
    ERR_ADDRESS: "address/size out of range",
    ERR_FLASH: "flash erase/program error",
    ERR_VERIFY: "CRC32 mismatch, image corrupted",
}


class ProtocolError(Exception):
    pass


class NackError(ProtocolError):
    def __init__(self, code: int):
        self.code = code
        super().__init__(f"NACK: {ERRORS.get(code, f'code {code}')}")


def crc16(data: bytes) -> int:
    """CRC16-CCITT, polynomial 0x1021, init 0xFFFF (same as the bootloader)."""
    return binascii.crc_hqx(data, 0xFFFF)


def frame(cmd: int, data: bytes = b"") -> bytes:
    body = bytes([cmd]) + struct.pack("<H", len(data)) + data
    return bytes([SOF]) + body + struct.pack("<H", crc16(body))


class Bootloader:
    def __init__(self, port: str, baud: int = 115200):
        self.ser = serial.Serial(port, baud, timeout=0.02)

    def close(self):
        self.ser.close()

    def _read_exact(self, n: int, timeout: float) -> bytes:
        data = b""
        deadline = time.monotonic() + timeout
        while len(data) < n:
            chunk = self.ser.read(n - len(data))
            if chunk:
                data += chunk
            elif time.monotonic() > deadline:
                raise ProtocolError("response incomplete")
        return data

    def read_response(self, timeout: float = 1.0):
        """Returns (type, answered_cmd, data). Skips bytes before SOF."""
        deadline = time.monotonic() + timeout
        while True:
            b = self.ser.read(1)
            if b and b[0] == SOF:
                break
            if time.monotonic() > deadline:
                raise ProtocolError("no response")
        hdr = self._read_exact(3, 0.5)
        rtype = hdr[0]
        n = struct.unpack("<H", hdr[1:3])[0]
        if n < 1 or n > RESPONSE_MAX:
            raise ProtocolError(f"invalid response length: {n}")
        body = self._read_exact(n + 2, 0.5)
        data, crc = body[:n], struct.unpack("<H", body[n:])[0]
        if crc16(hdr + data) != crc:
            raise ProtocolError("CRC error in response")
        return rtype, data[0], data[1:]

    def send_raw(self, packet: bytes):
        self.ser.reset_input_buffer()
        self.ser.write(packet)

    def command(self, cmd: int, data: bytes = b"", timeout: float = 1.0) -> bytes:
        self.send_raw(frame(cmd, data))
        rtype, answered, rsp = self.read_response(timeout)
        if answered != cmd:
            raise ProtocolError(f"response to another command: 0x{answered:02X}")
        if rtype == NACK:
            raise NackError(rsp[0] if rsp else 0)
        if rtype != ACK:
            raise ProtocolError(f"unexpected response type: 0x{rtype:02X}")
        return rsp

    def connect(self, timeout: float = 15.0):
        print("Looking for the bootloader...")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.send_raw(frame(CMD_PING))
            try:
                rtype, answered, _ = self.read_response(0.2)   # headroom for Bluetooth latency
                if rtype == ACK and answered == CMD_PING:
                    print("Connected, bootloader is in update mode.")
                    return
            except ProtocolError:
                pass
        raise ProtocolError("bootloader not found (right port? if the app has no bl_request, press reset)")


def expect_nack(bl: Bootloader, packet: bytes, cmd: int, err: int, name: str):
    bl.send_raw(packet)
    rtype, answered, rsp = bl.read_response(1.0)
    if rtype == NACK and answered == cmd and rsp and rsp[0] == err:
        print(f"  [PASS] {name}: NACK ({ERRORS[err]})")
        return True
    print(f"  [FAIL] {name}: type=0x{rtype:02X} cmd=0x{answered:02X} data={rsp.hex()}")
    return False


def cmd_ping(bl: Bootloader):
    bl.command(CMD_PING)
    print("PING -> ACK")


def get_info(bl: Bootloader) -> dict:
    rsp = bl.command(CMD_INFO)
    major, minor, addr, area, max_data, valid = struct.unpack("<BBIIHB", rsp[:13])
    info = dict(version=f"{major}.{minor}", addr=addr, area=area, max_data=max_data,
                valid=bool(valid), image_size=None, image_crc=None)
    if len(rsp) >= 21:
        info["image_size"], info["image_crc"] = struct.unpack("<II", rsp[13:21])
    return info


def cmd_info(bl: Bootloader):
    info = get_info(bl)
    print(f"Bootloader version : {info['version']}")
    print(f"Application address: 0x{info['addr']:08X}")
    print(f"Application area   : {info['area'] // 1024} KB")
    print(f"Max data per packet: {info['max_data']} bytes")
    print(f"Valid application  : {'yes' if info['valid'] else 'no'}")
    if info["image_size"]:
        print(f"Stored image       : {info['image_size']} bytes, CRC32 0x{info['image_crc']:08X}")
    elif info["image_size"] is not None:
        print("Stored image       : none")


def read_image(path: str, info: dict) -> bytes:
    """Reads the .bin file and checks that it looks like an application image."""
    if path.lower().endswith((".elf", ".hex")):
        raise ProtocolError("a raw .bin file is required (not .elf/.hex)")
    with open(path, "rb") as f:
        image = f.read()
    if len(image) < 8:
        raise ProtocolError("file too short")
    image += bytes((-len(image)) % 4)  # pad to a multiple of 4 (erased flash = 0 on L0)
    if len(image) > info["area"]:
        raise ProtocolError(f"image is {len(image)} bytes, area is {info['area']} bytes")

    sp, reset = struct.unpack("<II", image[:8])
    area_end = info["addr"] + info["area"]
    if not (0x20000000 <= sp <= 0x20005000):
        raise ProtocolError(f"first word (SP) is 0x{sp:08X}, not in RAM. Is this an application .bin?")
    if not (info["addr"] <= reset < area_end):
        raise ProtocolError(
            f"reset vector 0x{reset:08X} is outside the application area (0x{info['addr']:08X}..). "
            "This may be the bootloader's own .bin or a project not linked at 0x08004000.")
    return image


def chunk_size(info: dict) -> int:
    """Data per packet: the largest multiple of 64 the bootloader accepts.
    Bootloaders before 1.3 allow 256 (-> 192 bytes), 1.3 and later 260 (-> 256 bytes)."""
    room = info["max_data"] - 4
    return room // HALF_PAGE * HALF_PAGE if room >= HALF_PAGE else room // 4 * 4


def write_packet(bl: Bootloader, offset: int, chunk: bytes, attempts: int = 3):
    """Re-sends the packet on line errors. The bootloader does not mind writing
    the same data twice (it skips words that already hold that value)."""
    for i in range(attempts):
        try:
            bl.command(CMD_WRITE, struct.pack("<I", offset) + chunk, WRITE_TIMEOUT)
            return
        except NackError as e:
            if e.code not in (ERR_CRC, ERR_PARTIAL) or i == attempts - 1:
                raise ProtocolError(f"offset 0x{offset:05X}: {e}")
        except ProtocolError as e:
            if i == attempts - 1:
                raise ProtocolError(f"offset 0x{offset:05X}: {e}")
        time.sleep(0.1)


def flash_image(bl: Bootloader, path: str, corrupt: bool = False):
    info = get_info(bl)
    image = read_image(path, info)
    crc = zlib.crc32(image)
    step = chunk_size(info)
    print(f"Image: {path}, {len(image)} bytes, CRC32 0x{crc:08X}")
    print(f"Bootloader {info['version']}, {step} bytes per packet")

    payload = bytearray(image)
    if corrupt:
        pos = len(image) // 2
        payload[pos] ^= 0x01
        print(f"(test) flipping one bit of the byte at 0x{pos:05X} before sending")

    t0 = time.monotonic()
    print("Erasing...", end="", flush=True)
    bl.command(CMD_ERASE, struct.pack("<I", len(image)), ERASE_TIMEOUT)
    print(f" done ({time.monotonic() - t0:.1f} s)")

    t1 = time.monotonic()
    for offset in range(0, len(payload), step):
        write_packet(bl, offset, bytes(payload[offset:offset + step]))
        done = min(offset + step, len(payload))
        print(f"\rWriting: {done * 100 // len(payload):3d}%  ({done}/{len(payload)} bytes)",
              end="", flush=True)
    elapsed = time.monotonic() - t1
    print(f"  {elapsed:.1f} s, {len(image) / elapsed / 1024:.1f} KB/s")

    print("Verifying...", end="", flush=True)
    rsp = bl.command(CMD_VERIFY, struct.pack("<II", len(image), crc), VERIFY_TIMEOUT)
    print(" CRC32 matches, image recorded.")
    if not rsp or not rsp[0]:
        raise ProtocolError("CRC matches but the vector table looks invalid; the application will not be started")
    print(f"Total {time.monotonic() - t0:.1f} s.")


def cmd_flash(bl: Bootloader, path: str):
    flash_image(bl, path)
    cmd_run(bl)


def cmd_corrupt_test(bl: Bootloader, path: str):
    try:
        flash_image(bl, path, corrupt=True)
    except NackError as e:
        if e.code != ERR_VERIFY:
            raise
        print(" rejected (expected): CRC32 mismatch.")
    else:
        raise ProtocolError("corrupted image was ACCEPTED, this must not happen")

    results = []
    info = get_info(bl)
    results.append(not info["valid"])
    print(f"  [{'PASS' if results[-1] else 'FAIL'}] INFO: valid application {'no' if not info['valid'] else 'YES'}")
    try:
        bl.command(CMD_RUN)
        results.append(False)
        print("  [FAIL] RUN was accepted")
    except NackError as e:
        results.append(e.code == ERR_NO_APP)
        print(f"  [{'PASS' if results[-1] else 'FAIL'}] RUN: {e}")
    if not all(results):
        raise ProtocolError("corrupted image test failed")
    print("Corrupted image rejected, bootloader stayed in update mode.")
    print("Now flash a good image:  python fwupdate.py <port> flash app.bin")


def cmd_test(bl: Bootloader, count: int = 100):
    print(f"1) {count} random packets (1-{TEST_MAX_DATA} bytes):")
    total = 0
    t0 = time.monotonic()
    for i in range(count):
        n = random.randint(1, TEST_MAX_DATA)
        rsp = bl.command(CMD_DATA_TEST, os.urandom(n))
        received = struct.unpack("<H", rsp[:2])[0]
        if received != n:
            raise ProtocolError(f"packet {i}: sent {n} bytes, {received} bytes received")
        total += n
    elapsed = time.monotonic() - t0
    print(f"  [PASS] {count} packets, {total} bytes, {elapsed:.2f} s ({total / elapsed / 1024:.1f} KB/s)")

    print("2) Error cases:")
    results = []

    bad = bytearray(frame(CMD_DATA_TEST, b"corrupted data"))
    bad[-1] ^= 0xFF
    results.append(expect_nack(bl, bytes(bad), CMD_DATA_TEST, ERR_CRC, "bad CRC"))

    results.append(expect_nack(bl, frame(0x55), 0x55, ERR_CMD, "unknown command"))

    too_long = bytes([SOF, CMD_DATA_TEST]) + struct.pack("<H", 300)
    results.append(expect_nack(bl, too_long, CMD_DATA_TEST, ERR_LENGTH, "300-byte length"))

    partial = frame(CMD_DATA_TEST, bytes(100))[:50]
    results.append(expect_nack(bl, partial, CMD_DATA_TEST, ERR_PARTIAL, "partial packet"))

    bl.command(CMD_PING)
    print("3) PING -> ACK after the errors, link is healthy.")
    if not all(results):
        raise ProtocolError("some error tests failed")
    print("All tests passed.")


def cmd_run(bl: Bootloader):
    bl.command(CMD_RUN)
    print("Application started. Output from the board (2 s):")
    deadline = time.monotonic() + 2.0
    got = False
    while time.monotonic() < deadline:
        data = bl.ser.read(256)
        if data:
            got = True
            sys.stdout.write(data.decode("ascii", errors="replace"))
            sys.stdout.flush()
    if not got:
        print("(no output on this port; the application's printf goes to the ST-Link port)")
    print()


COMMANDS = {
    "ping": cmd_ping,
    "info": cmd_info,
    "test": cmd_test,
    "run": cmd_run,
    "flash": cmd_flash,
    "corrupt-test": cmd_corrupt_test,
}
NEEDS_FILE = {"flash", "corrupt-test"}


def main():
    ap = argparse.ArgumentParser(description="STM32L073 UART/Bluetooth bootloader host tool")
    ap.add_argument("port", help="serial port, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("command", choices=COMMANDS.keys())
    ap.add_argument("file", nargs="?", help="application .bin for flash / corrupt-test")
    args = ap.parse_args()
    if args.command in NEEDS_FILE:
        if not args.file:
            ap.error(f"{args.command} needs a .bin file")
        if not os.path.isfile(args.file):
            print(f"File not found: {args.file}")
            return 1

    try:
        print(f"Opening {args.port}... (a Bluetooth link may take a few seconds)")
        bl = Bootloader(args.port)
    except serial.SerialException as e:
        print(f"Cannot open port: {e}")
        return 1
    try:
        bl.connect()
        if args.command in NEEDS_FILE:
            COMMANDS[args.command](bl, args.file)
        else:
            COMMANDS[args.command](bl)
    except ProtocolError as e:
        print(f"\nERROR: {e}")
        return 1
    except serial.SerialException as e:
        print(f"\nERROR: serial link lost ({e})")
        return 1
    finally:
        bl.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
