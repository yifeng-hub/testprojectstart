"""Program an S2 mainboard App or the complete factory firmware over SWD."""
import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from datetime import datetime
from hashlib import sha256
from pathlib import Path
from struct import pack, pack_into, unpack, unpack_from
from zlib import crc32

from swd_training_capture import locate_pack, positive_number

ROOT = Path(__file__).resolve().parents[1]
BOOT = 0x00000
APP = 0x10000
SLOT = 0x30000
RECORDS = (0x70000, 0x72000)
RECORD_MAGIC = 0x4F544131
COMMIT = 0x434F4D54
MASK = 0xFFFFFFFF
ERASED_BYTE = b"\xff"
MONITOR = 0x2001DC00
VTOR = 0xE000ED08
APP_PROJECT = ROOT / "Project/MDK/X2MCXA175.uvprojx"
BOOT_PROJECT = ROOT / "Bootloader/MDK/MCXA175_Bootloader.uvprojx"
DEFAULT_APP_IMAGE = APP_PROJECT.parent / "release/X2MCXA175.bin"
DEFAULT_BOOT_IMAGE = BOOT_PROJECT.parent / "debug/MCXA175_boot.bin"
BOOT_PREFIX_SIZE = 7056
SUPPORTED_BOOT_PREFIX_SHA256 = {
    # Earlier S2 boards and the v1.0.6 and v1.0.7 factory images.
    "0c2114e465784da4320c616bdb248603c0a70834deb42fc4a633194034511d77",
    "641c7dc0e2d6466afcf0b9e68eef7b5492f4b2dce85c1997b6f27b0b90e5cbfa",
    "1b374905b63f30a209c899b694ad28b9d3af99530af7c76d48f0bba848887dd5",
}


def read_image(path, base=APP, capacity=SLOT):
    data = path.read_bytes()
    name = "App" if base == APP else "Bootloader"
    if not 256 <= len(data) <= capacity:
        raise ValueError(f"{name} image length is outside its Flash partition")
    stack, entry = unpack_from("<2I", data)
    if not (0x20000000 < stack <= 0x2001E000 and stack % 8 == 0
            and entry & 1 and base <= (entry & ~1) < base + len(data)):
        raise ValueError(f"Invalid S2 {name} vector; use the {name} linked at 0x{base:05X}")
    return data


def verify_bootloader(boot, expected=None):
    if boot == ERASED_BYTE * APP:
        raise RuntimeError("Bootloader partition is erased. Use -Factory for the first programming operation.")
    if expected is not None:
        if boot == expected.ljust(APP, ERASED_BYTE):
            return
        raise RuntimeError("Installed Bootloader differs from -BootImage.")
    digest = sha256(boot[:BOOT_PREFIX_SIZE]).hexdigest()
    if digest in SUPPORTED_BOOT_PREFIX_SHA256:
        return
    if DEFAULT_BOOT_IMAGE.is_file():
        expected = read_image(DEFAULT_BOOT_IMAGE, BOOT, APP)
        if boot == expected.ljust(APP, ERASED_BYTE):
            return
    raise RuntimeError(f"Unrecognized S2 Bootloader (SHA256 {digest}). "
                       "Supply its matching -BootImage or use -Factory to replace it.")


def find_keil(supplied):
    if supplied:
        executable = supplied.expanduser().resolve()
        if executable.is_file():
            return executable
        raise ValueError(f"Keil executable not found: {executable}")
    on_path = shutil.which("UV4.exe")
    if on_path:
        return Path(on_path)
    roots = [Path(os.environ.get("SystemDrive", "C:") + "/")]
    roots.extend(Path(os.environ[name]) for name in ("ProgramFiles", "ProgramFiles(x86)") if os.environ.get(name))
    for root in roots:
        executable = root / "Keil_v5/UV4/UV4.exe"
        if executable.is_file():
            return executable
    raise RuntimeError("Cannot find Keil UV4.exe. Pass -Keil or use -BootImage and -Image with current build outputs.")


def rebuild_keil(executable, project, target_name, output, log):
    previous = output.stat().st_mtime_ns if output.is_file() else None
    print(f"Rebuilding {target_name} (log: {log})")
    result = subprocess.run([str(executable), "-r", str(project), "-t", target_name, "-o", str(log)],
                            cwd=project.parent, timeout=900)
    if result.returncode not in (0, 1) or not output.is_file() or output.stat().st_mtime_ns == previous:
        raise RuntimeError(f"Keil did not generate a fresh {output.name} (exit {result.returncode}). See {log}")


def select_images(args):
    app_path = args.image or DEFAULT_APP_IMAGE
    boot_path = args.boot_image or (DEFAULT_BOOT_IMAGE if args.factory else None)
    if args.factory and not args.check_image and (args.image is None or args.boot_image is None):
        keil = find_keil(args.keil)
        logs = ROOT / ".tmp/swd_builds" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        logs.mkdir(parents=True)
        if args.boot_image is None:
            rebuild_keil(keil, BOOT_PROJECT, "MCXA175 Bootloader", boot_path, logs / "bootloader.log")
        if args.image is None:
            rebuild_keil(keil, APP_PROJECT, "X2MCXA175 Release", app_path, logs / "app.log")
    return app_path, boot_path


def decode_record(data):
    if unpack_from("<2I", data) != (RECORD_MAGIC, 2):
        return None
    if unpack_from("<3I", data, 108) != (crc32(data[:108]), COMMIT, COMMIT ^ MASK):
        return None
    record = unpack_from("<5I", data, 8)
    candidate_size = unpack_from("<I", data, 28)[0]
    attempts = unpack_from("<I", data, 44)[0]
    if record[1] > 2 or not 8 <= record[2] <= SLOT or attempts != 0:
        return None
    if record[1] != 0 and not 8 <= candidate_size <= SLOT:
        return None
    return record


def latest_record(records):
    latest = None
    for address, data in records.items():
        record = decode_record(data)
        if record is None:
            continue
        if latest is None or 0 < ((record[0] - latest[1][0]) & MASK) < 0x80000000:
            latest = address, record
    return latest


def new_record(sequence, size, checksum, version):
    data = bytearray(128)
    pack_into("<7I", data, 0, RECORD_MAGIC, 2, sequence, 0, size, checksum, version)
    pack_into("<3I", data, 108, crc32(data[:108]), COMMIT, COMMIT ^ MASK)
    return bytes(data)


def program_factory(write, image, boot_image, version, latest):
    destination = RECORDS[1] if latest and latest[0] == RECORDS[0] else RECORDS[0]
    sequence = ((latest[1][0] + 1) & MASK) if latest else 1
    if latest and latest[1][1] != 0:
        # Cancel a pending OTA while the old App still matches its active image metadata.
        write(destination, new_record(sequence, *latest[1][2:5]))
        destination = latest[0]
        sequence = (sequence + 1) & MASK

    write(APP, image.ljust(SLOT, ERASED_BYTE))
    write(BOOT, boot_image.ljust(APP, ERASED_BYTE))
    checksum = crc32(image)
    write(destination, new_record(sequence, len(image), checksum, version))
    mirror = RECORDS[1] if destination == RECORDS[0] else RECORDS[0]
    record = new_record((sequence + 1) & MASK, len(image), checksum, version)
    write(mirror, record)
    return mirror, record


def monitor_state(read):
    magic, version, words, generation = unpack("<4I", read(MONITOR, 16))
    if magic != 0x53325357 or version != 2 or not 0x45 <= words <= 124 or not generation or generation & 1:
        return None
    size = 504
    bank = read(MONITOR + 16 + ((generation >> 1) & 1) * size, size)
    if unpack_from("<I", bank)[0] != generation or unpack_from("<I", bank, size - 4)[0] != generation:
        return None
    return tuple(unpack_from("<I", bank, (index + 1) * 4)[0] for index in (1, 4, 0x44))


def wait_for_standby(target, read):
    deadline = time.monotonic() + 10
    previous = None
    while time.monotonic() < deadline:
        if target.read32(VTOR) == APP:
            state = monitor_state(read)
            if state is not None:
                uptime, owner, phase = state
                if phase != 0 or owner not in (0, 3):
                    raise RuntimeError("The existing App is in active control or remote ownership; exit the mode first")
                if previous is not None and uptime != previous:
                    return
                previous = uptime
        time.sleep(0.08)
    raise RuntimeError("Cannot verify a live S2 App in standby")


def flash(image, boot_image, version, args):
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    from pyocd.flash.loader import FlashLoader

    probes = ConnectHelper.get_all_connected_probes(blocking=False, unique_id=os.environ.get("S2_SWD_PROBE"))
    if len(probes) != 1:
        raise RuntimeError("Expected one CMSIS-DAP probe. Use S2_SWD_PROBE if multiple are connected")
    probe = probes[0]
    options = {
        "connect_mode": "attach", "dap_protocol": "swd", "frequency": int(args.mhz * 1_000_000),
        "reset_type": "hw", "auto_unlock": False, "resume_on_disconnect": False, "no_config": True,
        "user_script": os.devnull, "target_override": "MCXA175VLH", "pack": str(locate_pack(args.pack)),
        "cmsis_dap.limit_packets": True, "cmsis_dap.deferred_transfers": False,
    }
    # Target and pack are explicit. Avoid a second USB handshake during board auto-detection.
    probe.create_associated_board = lambda: None
    with Session(probe, options=options) as session:
        target = session.target

        def read(address, size):
            data = bytearray()
            for offset in range(0, size, 2048):
                count = (min(size - offset, 2048) + 3) // 4
                words = target.read_memory_block32(address + offset, count)
                data.extend(pack(f"<{count}I", *words))
            return bytes(data[:size])

        def write(address, data):
            loader = FlashLoader(session, chip_erase="sector", smart_flash=True, trust_crc=False, keep_unwritten=True)
            loader.add_data(address, data)
            loader.commit()
            if read(address, len(data)) != data:
                raise RuntimeError(f"Readback failed at 0x{address:05X}")

        boot = read(BOOT, APP)
        if not args.factory:
            verify_bootloader(boot, boot_image)
        records = {address: read(address, 128) for address in RECORDS}
        latest = latest_record(records)
        if not args.factory and latest and latest[1][1] != 0:
            raise RuntimeError("An OTA install is pending. Resolve it before programming the App")
        if target.get_state() != Target.State.HALTED and target.read32(VTOR) == APP:
            wait_for_standby(target, read)

        current = read(APP, SLOT)
        if latest:
            current_size, current_crc = latest[1][2:4]
            if not 256 <= current_size <= SLOT or crc32(current[:current_size]) != current_crc:
                print("Existing App does not match its startup record; replacing both App and startup record.")
        backup = ROOT / ".tmp/swd_backups" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        backup.mkdir(parents=True)
        (backup / "app_slot.bin").write_bytes(current)
        (backup / "boot.bin").write_bytes(boot)
        for address, raw in records.items():
            (backup / f"record_{address:05x}.bin").write_bytes(raw)
        print(f"Backup: {backup}")

        target.reset_and_halt(reset_type=Target.ResetType.HARDWARE)
        target.write_core_register("primask", 1)
        if args.factory:
            destination, record = program_factory(write, image, boot_image, version, latest)
            print("Factory Bootloader, App and both startup records verified by readback")
        else:
            destination = next(address for address in RECORDS if latest is None or address != latest[0])
            sequence = ((latest[1][0] + 1) & MASK) if latest else 1
            record = new_record(sequence, len(image), crc32(image), version)
            if current[:len(image)] != image:
                write(APP, image)
            write(destination, record)
            preserved = next(address for address in RECORDS if address != destination)
            if read(BOOT, APP) != boot or read(preserved, 128) != records[preserved]:
                raise RuntimeError("Bootloader or preserved record changed unexpectedly")
        verified = {address: read(address, 128) for address in RECORDS}
        expected = decode_record(record)
        if latest_record(verified) != (destination, expected):
            raise RuntimeError("The new startup record is not active")
        print(f"App and startup record verified, sequence {expected[0]}, CRC32 {expected[3]:08X}")

        target.reset(reset_type=Target.ResetType.SYSRESETREQ)
        if target.get_state() == Target.State.HALTED:
            target.resume()
        if args.factory:
            print("Waiting for App standby. If the panel remains off, hold M to power on.")
        wait_for_standby(target, read)
        print("Startup verified: App running in standby")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", type=Path, help="Use this prebuilt App image.")
    parser.add_argument("--factory", action="store_true", help="Program Bootloader, App and both startup records.")
    parser.add_argument("--boot-image", type=Path, help="Prebuilt factory Bootloader or expected installed image.")
    parser.add_argument("--keil", type=Path, help="Path to UV4.exe for factory builds.")
    parser.add_argument("--mhz", type=positive_number, default=2)
    parser.add_argument("--pack")
    parser.add_argument("--check-image", action="store_true")
    args = parser.parse_args()
    try:
        app_path, boot_path = select_images(args)
        image = read_image(app_path)
        boot_image = read_image(boot_path, BOOT, APP) if boot_path else None
        source = (ROOT / "Bootloader/Common/ota_storage.h").read_bytes()
        version = int(re.search(rb"^#define OTA_FIRMWARE_VERSION (0x[\dA-Fa-f]+)", source, re.MULTILINE)[1], 16)
        if args.factory:
            print(f"Factory Bootloader: {boot_path.resolve()} · {len(boot_image)} bytes")
        print(f"Image: {app_path.resolve()} · {len(image)} bytes · CRC32 {crc32(image):08X}")
        print(f"Startup version: {(version >> 16) & 0xFF}.{(version >> 8) & 0xFF}.{version & 0xFF}")
        if not args.check_image:
            flash(image, boot_image, version, args)
        return 0
    except Exception as failure:
        print(f"Programming failed: {failure}", file=sys.stderr)
        if any(message in str(failure).casefold() for message in ("already open", "timeout reading from probe", "unable to open device")):
            print("Disconnect Console SWD and Keil debugging. Replug only the CMSIS-DAP USB cable if needed.",
                  file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
