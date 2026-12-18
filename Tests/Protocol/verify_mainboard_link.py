"""Real hardware acceptance: ZQWL/COM, firmware register service, then desktop UI.

Run with Tools/.venv/Scripts/python.exe Tests/Protocol/verify_mainboard_link.py --port COM27
Changes only the brain timeout, always restores it, never sends motion/enable commands.
"""
import argparse
import json
from pathlib import Path
import struct
import sys
import time
import tkinter as tk

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools"))
import can
from mainboard_monitor import Monitor, REGISTERS, request
from mainboard_transport import open_bus


def exchange(bus, address, value=None, expected_status=0):
    bus.send(can.Message(arbitration_id=0x601, is_extended_id=False, is_fd=True,
                         bitrate_switch=True, data=request(address, value)))
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        message = bus.recv(timeout=0)
        if message is not None and len(message.data) == 8:
            op, status, reply_address, result = struct.unpack("<BBHI", message.data)
            if (reply_address, op) == (address, 0x81 if value is None else 0x82):
                assert status == expected_status, (address, value, status)
                return result
        time.sleep(0.001)
    raise AssertionError(f"No mainboard reply: address=0x{address:04X}")


def wait_ui(root, predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        root.update()
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError("Desktop UI acceptance timed out")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--channel", type=int, default=0)
    args = parser.parse_args()
    results = {"port": args.port, "channel": args.channel, "checks": []}
    bus = open_bus("zqwl", args.port, args.channel)
    original = None
    try:
        assert exchange(bus, 0) == 1
        original = exchange(bus, 34)
        for value in (100, 750, 5000, original):
            assert exchange(bus, 34, value) == value
            assert exchange(bus, 34) == value
        for value in (0, 99, 5001, 0xFFFFFFFF):
            exchange(bus, 34, value, expected_status=3)
            assert exchange(bus, 34) == original
        exchange(bus, 0, 2, expected_status=3)
        exchange(bus, 48, expected_status=2)
        exchange(bus, 32, 2, expected_status=3)
        exchange(bus, 33, 2, expected_status=3)
        for address in (32, 33):
            value = exchange(bus, address)
            assert exchange(bus, address, value) == value
            assert exchange(bus, address) == value
        start = time.monotonic()
        for _ in range(10):
            for address in range(48):
                exchange(bus, address)
        results["checks"].append("480 consecutive register reads without timeout")
        results["read_duration_s"] = time.monotonic() - start
        results["checks"].append("Configuration bounds, write ACK, independent readback, invalid and read-only rejection")
    finally:
        if original is not None:
            exchange(bus, 34, original)
        bus.shutdown()

    root = tk.Tk()
    root.withdraw()
    monitor = Monitor(root)
    monitor.channel.set(args.port)
    monitor.can_channel.set(str(args.channel))
    try:
        monitor.connect()
        wait_ui(root, lambda: monitor.verified)
        wait_ui(root, lambda: len(monitor.samples) == len(REGISTERS))
        monitor.tree.selection_set("34")
        test_value = 750 if original != 750 else 1000
        monitor.value.set(str(test_value))
        monitor.write()
        wait_ui(root, lambda: f"0x0022 = {test_value}" in monitor.status.get())
        assert monitor.tree.set("34", "value") == str(test_value)
        monitor.value.set(str(original))
        monitor.write()
        wait_ui(root, lambda: f"0x0022 = {original}" in monitor.status.get())
        monitor.disconnect()
        assert not monitor.verified and monitor.bus is None
        monitor.connect()
        wait_ui(root, lambda: monitor.verified)
        results["checks"].append("Desktop connect, all displayed registers, write/readback, restore, disconnect/reconnect")
    finally:
        monitor.close()
        # Independently restore and verify even if a desktop assertion fails.
        bus = open_bus("zqwl", args.port, args.channel)
        try:
            exchange(bus, 34, original)
            assert exchange(bus, 34) == original
        finally:
            bus.shutdown()
    results["original_timeout_restored"] = original
    output = ROOT / "Artifacts/register_link_validation/hardware_result.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
