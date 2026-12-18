"""CAN FD OTA 发送/帧生成工具。需要 python-can 及适配器的 CAN FD 驱动。"""
import argparse
import binascii
import json
from pathlib import Path
import secrets
import struct
import time
import zlib


def version_value(text):
    parts = [int(part) for part in text.split('.')]
    if len(parts) != 3 or any(part < 0 or part > 255 for part in parts):
        raise argparse.ArgumentTypeError('版本格式为 major.minor.patch，各字段 0..255')
    return parts


def requests(image, version, session):
    sequence = 0

    def packet(command, length, flags=1):
        nonlocal sequence
        data = bytearray(length)
        struct.pack_into('<BBHI', data, 0, command, flags, sequence, session)
        sequence = (sequence + 1) & 0xFFFF
        return data

    crc = zlib.crc32(image)
    data = packet(0x60, 32)
    struct.pack_into('<IIHH', data, 8, len(image), crc, 48, (len(image) + 47) // 48)
    data[20:23] = bytes(version)
    yield data
    yield packet(0x61, 8)
    for block, offset in enumerate(range(0, len(image), 48)):
        chunk = image[offset:offset + 48]
        data = packet(0x62, 64, flags=0)
        struct.pack_into('<IH', data, 8, block, len(chunk))
        data[14:14 + len(chunk)] = chunk
        struct.pack_into('<H', data, 62, binascii.crc_hqx(data[4:62], 0xFFFF))
        yield data
    data = packet(0x63, 16)
    struct.pack_into('<II', data, 8, len(image), crc)
    yield data
    yield packet(0x64, 8)


def exchange(bus, can_module, request_id, response_id, data, timeout):
    expected_block = struct.unpack_from('<I', data, 8)[0] if data[0] == 0x62 else None
    for attempt in range(6):
        bus.send(can_module.Message(arbitration_id=request_id, is_extended_id=False,
                                  is_fd=True, bitrate_switch=True, data=data), timeout=timeout)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            reply = bus.recv(max(0, deadline - time.monotonic()))
            if reply is None:
                break
            payload = reply.data
            if (reply.arbitration_id != response_id or reply.is_extended_id or not reply.is_fd
                    or not reply.bitrate_switch or len(payload) != 16
                    or payload[0] not in (0x70, 0x71) or payload[1] != data[0]
                    or payload[2:8] != data[2:8]):
                continue
            if expected_block is not None and struct.unpack_from('<I', payload, 8)[0] != expected_block:
                continue
            if payload[0] == 0x71 or payload[12] != 0:
                raise RuntimeError(f'OTA NACK: cmd=0x{data[0]:02X}, result=0x{payload[12]:02X}')
            return
        print(f'等待响应超时，cmd=0x{data[0]:02X}，发送次数={attempt + 1}')
    raise TimeoutError(f'OTA cmd=0x{data[0]:02X} 无响应')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', type=Path, help='链接到目标 App 地址的独立 App BIN')
    parser.add_argument('--version', required=True, type=version_value)
    parser.add_argument('--target', choices=('self', 'motor'), default='self')
    parser.add_argument('--node', type=int, default=1)
    parser.add_argument('--session', type=lambda value: int(value, 0))
    parser.add_argument('--dry-run', type=Path, help='仅输出 JSON 帧，不连接设备')
    parser.add_argument('--interface', help='python-can interface，例如支持 CAN FD 的适配器后端')
    parser.add_argument('--channel', help='适配器通道，按驱动要求填写')
    parser.add_argument('--timeout', type=float, default=1.0, help='逐帧 ACK 超时秒数，含擦除等待')
    args = parser.parse_args()
    image = args.image.read_bytes()
    if not 8 <= len(image) <= 0x30000:
        parser.error('镜像长度须为 8..196608 字节。')
    if not 1 <= args.node <= 63 or args.timeout <= 0:
        parser.error('Node 必须为 1..63，timeout 必须大于 0。')
    session = args.session if args.session is not None else secrets.randbelow(0xFFFFFFFF) + 1
    if not 1 <= session <= 0xFFFFFFFF:
        parser.error('Session 必须为非零 uint32。')
    if args.target == 'self':
        sp, entry = struct.unpack_from('<II', image)
        if not (0x20000000 < sp <= 0x2001E000 and sp % 8 == 0 and entry & 1
                and 0x10000 <= (entry & ~1) < 0x10000 + len(image)):
            parser.error('主控 App 向量错误，须链接到 0x10000。')
    request_id = 0x501 if args.target == 'self' else 0x400 + args.node
    response_id = 0x581 if args.target == 'self' else 0x480 + args.node
    if args.dry_run:
        frames = [{'id': f'0x{request_id:03X}', 'length': len(data), 'fd': True, 'brs': True,
                   'data': data.hex(' ')} for data in requests(image, args.version, session)]
        args.dry_run.write_text(json.dumps(frames, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f'已生成 {len(frames)} 帧；未连接设备。')
        return
    if not args.interface or args.channel is None:
        parser.error('实机发送必须明确提供 --interface 和 --channel。')
    import can
    with can.Bus(interface=args.interface, channel=args.channel, fd=True,
                 bitrate=1000000, data_bitrate=5000000) as bus:
        for data in requests(image, args.version, session):
            exchange(bus, can, request_id, response_id, data, args.timeout)
            if data[0] == 0x62:
                block = struct.unpack_from('<I', data, 8)[0]
                print(f'已确认 {min((block + 1) * 48, len(image))}/{len(image)} 字节')
    print('ACTIVATE 已确认；请检查设备重启和新版本，响应不代表启动验证完成。')


if __name__ == '__main__':
    main()
