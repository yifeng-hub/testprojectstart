"""Wrap an S2 motor App BIN for transfer through the Tuya MCU OTA channel."""

import argparse
from pathlib import Path
from struct import pack, unpack_from
from zlib import crc32

from canfd_ota import version_value


HEADER_BYTES = 32
STAGING_BYTES = 0x30000
MOTOR_APP_BASE = 0x8000
SIDE_MASK = {"left": 1, "right": 2, "both": 3}


def make_package(image, version, mask):
    if not 8 <= len(image) <= STAGING_BYTES - HEADER_BYTES:
        raise ValueError("电机 App 镜像长度超出 8～196576 字节")
    stack, reset = unpack_from("<II", image)
    if not (0x20000000 < stack <= 0x2001E000 and stack % 8 == 0 and reset & 1
            and MOTOR_APP_BASE <= (reset & ~1) < MOTOR_APP_BASE + len(image)):
        raise ValueError("电机向量无效，请使用链接到 0x8000 的 S2 电机 OTA App BIN")
    encoded_version = int.from_bytes(bytes(version), "big")
    if encoded_version == 0:
        raise ValueError("目标版本必须大于 0.0.0")
    header = pack("<4sBBHIIIII", b"S2MO", 1, mask, 0, len(image), encoded_version, crc32(image), 0, 0)
    return header + pack("<I", crc32(header)) + image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path, help="链接到 0x8000 的 S2 电机 OTA App BIN")
    parser.add_argument("--version", type=version_value, required=True)
    parser.add_argument("--side", choices=SIDE_MASK, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.image.resolve() == args.output.resolve():
        parser.error("输出路径必须与源镜像不同")
    try:
        image = args.image.read_bytes()
        package = make_package(image, args.version, SIDE_MASK[args.side])
        args.output.write_bytes(package)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"{args.output}: {len(package)} 字节，电机镜像 CRC32={crc32(image):08X}")


if __name__ == "__main__":
    main()
