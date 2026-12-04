"""Load a course demo image through the STM32 UART ROM bootloader into SRAM."""
import argparse
from functools import reduce
import os
from pathlib import Path
import select
import struct
import sys
import termios
import time

RAM_START = 0x20008000
RAM_END = 0x2001C000
STACK_TOP = 0x20020000
ACK = b"\x79"


class Bootloader:
    def __init__(self, fd):
        self.fd = fd

    def receive(self, length, timeout=2.0):
        data = bytearray()
        deadline = time.monotonic() + timeout
        while len(data) < length:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.fd], [], [], remaining)[0]:
                raise TimeoutError("No complete reply from the bootloader.")
            chunk = os.read(self.fd, length - len(data))
            if not chunk:
                raise OSError("Serial device disconnected.")
            data.extend(chunk)
        return bytes(data)

    def request(self, packet, stage):
        remaining = memoryview(packet)
        while remaining:
            if not select.select([], [self.fd], [], 2.0)[1]:
                raise TimeoutError(f"{stage}: serial write timed out")
            remaining = remaining[os.write(self.fd, remaining):]
        self.expect_ack(stage)

    def expect_ack(self, stage):
        result = self.receive(1)
        if result != ACK:
            raise ValueError(f"{stage}: expected ACK, received {result.hex()}")

    def command(self, command):
        self.request(bytes((command, 0xFF ^ command)), f"command {command:02X}")

    def address(self, address):
        if not RAM_START <= address < RAM_END:
            raise ValueError("Address falls outside the SRAM demo allocation.")
        encoded = address.to_bytes(4, "big")
        self.request(encoded + bytes((reduce(int.__xor__, encoded),)), "address")

    def load(self, image):
        if not (0 < len(image) <= RAM_END - RAM_START and len(image) % 4 == 0):
            raise ValueError("Image must fit in the word-aligned SRAM allocation.")
        self.request(b"\x7f", "bootloader sync")
        self.command(0x02)
        chip_id = int.from_bytes(self.receive(1 + self.receive(1)[0]), "big")
        self.expect_ack("device ID")
        if chip_id != 0x0413:
            raise ValueError(f"Unexpected chip ID: 0x{chip_id:04x}.")
        for offset in range(0, len(image), 256):
            block = image[offset:offset + 256]
            self.command(0x31)
            self.address(RAM_START + offset)
            payload = bytes((len(block) - 1,)) + block
            self.request(payload + bytes((reduce(int.__xor__, payload),)), "SRAM write")
        for offset in range(0, len(image), 256):
            expected = image[offset:offset + 256]
            self.command(0x11)
            self.address(RAM_START + offset)
            length = len(expected) - 1
            self.request(bytes((length, 0xFF ^ length)), "SRAM read length")
            if self.receive(len(expected)) != expected:
                raise ValueError(f"SRAM readback mismatch at offset {offset}.")
        print(f"Verified {len(image)} bytes in SRAM.", file=sys.stderr)
        self.command(0x21)
        self.address(RAM_START)


def configure_serial(fd):
    settings = termios.tcgetattr(fd)
    settings[0] = termios.INPCK
    settings[1] = settings[3] = 0
    flow = sum(getattr(termios, name, 0)
               for name in ("CCTS_OFLOW", "CRTS_IFLOW", "CDTR_IFLOW", "CDSR_OFLOW"))
    settings[2] &= ~(termios.CSIZE | termios.PARODD | termios.CSTOPB | termios.HUPCL | flow)
    settings[2] |= termios.CS8 | termios.PARENB | termios.CREAD | termios.CLOCAL
    settings[4] = settings[5] = termios.B57600
    settings[6][termios.VMIN] = 1
    settings[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, settings)
    termios.tcflush(fd, termios.TCIFLUSH)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Mac USB UART device, e.g. /dev/cu.usbserial-110")
    parser.add_argument("--image", type=Path,
                        default=Path(__file__).resolve().parents[1] / "build/cup_pso_sram.bin")
    parser.add_argument("--monitor", action="store_true", help="read UART after loading")
    args = parser.parse_args()

    image = args.image.read_bytes()
    image += bytes(-len(image) % 4)
    if not 512 < len(image) <= RAM_END - RAM_START:
        raise ValueError("Image does not fit in the allocated SRAM range.")
    stack, entry = struct.unpack_from("<II", image)
    if stack != STACK_TOP or not (entry & 1 and RAM_START + 512 <= (entry & ~1) < RAM_START + len(image)):
        raise ValueError("Image does not have the expected SRAM stack and Thumb reset vector.")

    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        original = termios.tcgetattr(fd)
        try:
            configure_serial(fd)
            Bootloader(fd).load(image)
            print("Started SRAM firmware. Ordinary reset returns to Flash.", file=sys.stderr)
            while args.monitor and select.select([fd], [], [])[0]:
                data = os.read(fd, 1024)
                if not data:
                    break
                sys.stdout.buffer.write(data)
                sys.stdout.buffer.flush()
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, original)
    finally:
        os.close(fd)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, TimeoutError) as error:
        sys.exit(f"SRAM load failed: {error}")
