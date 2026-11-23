"""AR1 binary protocol shared with the independent STM32 arm recorder."""
import struct

MAX_PAYLOAD = 64


def crc16(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def encode(kind, session, sequence=0, payload=b""):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = struct.pack("<BBHII", 1, ord(kind), len(payload), session, sequence) + payload
    return b"AR" + body + struct.pack("<H", crc16(body))


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_frames = 0

    def feed(self, data):
        # The caller reads at most 256 bytes. Even hostile input stays bounded.
        self.buffer.extend(data[-512:])
        if len(self.buffer) > 1024:
            del self.buffer[:-512]
        frames = []
        while len(self.buffer) >= 2:
            start = self.buffer.find(b"AR")
            if start < 0:
                self.buffer[:] = b"A" if self.buffer[-1] == ord("A") else b""
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 6:
                break
            length = self.buffer[4] | (self.buffer[5] << 8)
            if self.buffer[2] != 1 or length > MAX_PAYLOAD:
                self.bad_frames += 1
                del self.buffer[0]
                continue
            size = length + 16
            if len(self.buffer) < size:
                break
            block = bytes(self.buffer[:size])
            if crc16(block[2:-2]) != struct.unpack("<H", block[-2:])[0]:
                self.bad_frames += 1
                del self.buffer[0]
                continue
            _, kind, _, session, sequence = struct.unpack("<BBHII", block[2:14])
            frames.append((chr(kind), session, sequence, block[14:-2]))
            del self.buffer[:size]
        return frames
