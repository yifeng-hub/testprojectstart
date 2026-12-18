"""Scan Windows BLE advertisements and inspect a selected device's GATT services."""

import argparse
import asyncio
import json
import math
import re
import sys

from bleak import BleakClient, BleakError, BleakScanner


TUYA_SERVICE_UUID = "0000fd50-0000-1000-8000-00805f9b34fb"


def scan_duration(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("scan duration must be a positive finite number")
    return seconds


def bluetooth_address(value):
    if not re.fullmatch(r"(?:[0-9A-Fa-f]{2}[:\-]){5}[0-9A-Fa-f]{2}", value):
        raise argparse.ArgumentTypeError("expected a Bluetooth address such as AA:BB:CC:DD:EE:FF")
    return value.replace("-", ":").upper()


async def scan(seconds, show_all):
    advertisements = await BleakScanner.discover(timeout=seconds, return_adv=True)
    devices = []
    for device, advertisement in advertisements.values():
        name = advertisement.local_name or device.name or ""
        services = sorted(set(advertisement.service_uuids) | set(advertisement.service_data))
        tuya_candidate = TUYA_SERVICE_UUID in services or any(
            token in name.casefold() for token in ("tuya", "t3-u")
        )
        if show_all or tuya_candidate:
            devices.append({
                "address": device.address,
                "name": name,
                "rssi_dbm": advertisement.rssi,
                "advertised_services": services,
                "tuya_candidate": tuya_candidate,
            })
    devices.sort(key=lambda device: device["rssi_dbm"], reverse=True)
    return {"observed": len(advertisements), "devices": devices}


async def inspect(address, seconds):
    device = await BleakScanner.find_device_by_address(address, timeout=seconds)
    if device is None:
        raise BleakError(f"{address} did not advertise during the scan")
    async with BleakClient(device, pair=False, timeout=seconds) as client:
        return {
            "address": device.address,
            "name": device.name,
            "services": [
                {
                    "uuid": service.uuid,
                    "characteristics": [
                        {"uuid": characteristic.uuid, "properties": characteristic.properties}
                        for characteristic in service.characteristics
                    ],
                }
                for service in client.services
            ],
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--all", action="store_true", help="show advertisements from all devices")
    mode.add_argument("--address", type=bluetooth_address, help="inspect GATT services at this address")
    parser.add_argument("--seconds", type=scan_duration, default=12.0, help="scan timeout")
    args = parser.parse_args()
    try:
        operation = inspect(args.address, args.seconds) if args.address else scan(args.seconds, args.all)
        result = asyncio.run(operation)
    except (BleakError, OSError, ValueError) as error:
        print(f"BLE probe failed: {error}", file=sys.stderr)
        return 1
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
