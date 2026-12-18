"""Motor CAN FD V1.0 and ZQWL USB CDC V1.05 wire formats.

MIT uses 0x06 and emergency stop 0x05, as specified by the payload
tables and examples (the section headings in the motor PDF are reversed).
"""

import math
import struct
from dataclasses import dataclass

FD_LENGTHS = (*range(9), 12, 16, 20, 24, 32, 48, 64)


@dataclass(frozen=True)
class CanFrame:
    channel: int
    can_id: int
    data: bytes
    fd: bool = True
    brs: bool = True
    extended: bool = False
    remote: bool = False


def encode_frame(frame):
    if not 0 <= frame.channel <= 7:
        raise ValueError("CAN 通道必须在 0～7 之间")
    limit = 0x1FFFFFFF if frame.extended else 0x7FF
    if not 0 <= frame.can_id <= limit:
        raise ValueError("CAN ID 越界")
    size = len(frame.data)
    if size not in (FD_LENGTHS if frame.fd else range(9)):
        raise ValueError("无效的 CAN FD 数据长度")
    info1 = size | ((frame.channel & 1) << 7)
    info2 = ((frame.channel >> 1) << 3) | (int(frame.extended) << 2)
    info2 |= (int(frame.remote) << 1) | int(frame.brs and frame.fd)
    identifier = frame.can_id | (0x80000000 if frame.fd else 0)
    return bytes((0x5A, info1, info2)) + struct.pack(">I", identifier) + frame.data + b"\xA5"


def config_command(function, data=b"", write=True):
    if len(data) > 16:
        raise ValueError("配置参数长度超过 16 字节")
    return b"I;" + bytes((function, 0x57 if write else 0x52)) + data.ljust(16, b"\0") + b"E."


class AdapterParser:
    """Bounded streaming parser; heartbeat/config payloads are never CAN data."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        events = []
        while self.buffer:
            if self.buffer[0] == 0x49:
                if len(self.buffer) < 2:
                    break
                if self.buffer[1] != 0x3B:
                    del self.buffer[0]
                    continue
                size, kind = 22, "config"
            elif self.buffer[0] == 0x5A:
                if len(self.buffer) < 2:
                    break
                marker = self.buffer[1]
                if marker in (0xFF, 0xFE):
                    size, kind = (17 if marker == 0xFF else 32), "heartbeat"
                else:
                    length = marker & 0x7F
                    if length not in FD_LENGTHS:
                        del self.buffer[0]
                        continue
                    size, kind = length + 8, "frame"
            else:
                del self.buffer[0]
                continue
            if len(self.buffer) < size:
                break
            packet = bytes(self.buffer[:size])
            valid_tail = packet[-2:] == b"E." if kind == "config" else packet[-1] == 0xA5
            if not valid_tail:
                del self.buffer[0]
                continue
            del self.buffer[:size]
            if kind != "frame":
                events.append((kind, packet))
                continue
            info = packet[2]
            identifier = struct.unpack_from(">I", packet, 3)[0]
            extended, fd = bool(info & 4), bool(identifier & 0x80000000)
            can_id = identifier & 0x7FFFFFFF
            if can_id > (0x1FFFFFFF if extended else 0x7FF) or (not fd and size > 16):
                continue
            events.append((kind, CanFrame(
                ((info >> 3) & 3) * 2 + (packet[1] >> 7), can_id,
                packet[7:-1], fd, bool(info & 1), extended, bool(info & 2))))
        return events

