"""合并首次烧录镜像；不连接或烧录设备。"""
import argparse
from pathlib import Path
import struct

APP_BASE = 0x10000
SLOT_SIZE = 0x30000


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--boot', type=Path, default=root / 'Bootloader/MDK/debug/MCXA175_boot.bin')
    parser.add_argument('--app', type=Path, default=root / 'Project/MDK/debug/X2MCXA175.bin')
    parser.add_argument('--output', type=Path, default=root / 'Project/MDK/factory_master.bin')
    args = parser.parse_args()
    boot, app = args.boot.read_bytes(), args.app.read_bytes()
    if not 8 <= len(boot) <= APP_BASE or not 8 <= len(app) <= SLOT_SIZE:
        parser.error('Bootloader 或 App 大小超出分区。')
    for payload, base in ((boot, 0), (app, APP_BASE)):
        sp, entry = struct.unpack_from('<II', payload)
        if not (0x20000000 < sp <= 0x2001E000 and sp % 8 == 0 and entry & 1
                and base <= (entry & ~1) < base + len(payload)):
            parser.error(f'0x{base:X} 镜像向量无效，检查链接地址。')
    # 补齐整个 App 分区，首次记录的整分区 CRC 不依赖旧 Flash 残留。
    output = boot.ljust(APP_BASE, b'\xff') + app.ljust(SLOT_SIZE, b'\xff')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(output)
    print(f'{args.output}: {len(output)} bytes, Boot@0x0 App@0x10000')


if __name__ == '__main__':
    main()
