"""Standalone executable acceptance; never issues motor control commands."""
import json
from pathlib import Path
import struct
import time

import can
from mainboard_transport import open_bus


def verify_link(port, report):
    results = {"port": port, "success": False}
    bus = None
    original = None

    def exchange(address, value=None):
        payload = struct.pack("<BBHI", 1 if value is None else 2, 0, address, value or 0)
        bus.send(can.Message(arbitration_id=0x601, is_extended_id=False, is_fd=True,
                             bitrate_switch=True, data=payload))
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            reply = bus.recv(timeout=0)
            if reply is not None and len(reply.data) == 8:
                op, status, addr, result = struct.unpack("<BBHI", reply.data)
                if addr == address and op == (0x81 if value is None else 0x82):
                    if status:
                        raise RuntimeError(f"Register {address}: status {status}")
                    return result
            time.sleep(0.001)
        raise TimeoutError(f"Mainboard register {address}: no response")

    try:
        bus = open_bus("zqwl", port)
        results["protocol"] = exchange(0)
        if results["protocol"] != 1:
            raise RuntimeError("Unsupported mainboard protocol")
        original = exchange(34)
        test = 750 if original != 750 else 1000
        if exchange(34, test) != test or exchange(34) != test:
            raise RuntimeError("Configuration write/readback mismatch")
        results["configuration_readback"] = test
        for address in range(48):
            exchange(address)
        results["register_reads"] = 48
        results["success"] = True
    except Exception as error:
        results["error"] = str(error)
    finally:
        if bus is not None:
            try:
                if original is not None:
                    exchange(34, original)
                    if exchange(34) != original:
                        raise RuntimeError("Original configuration not restored")
                    results["timeout_restored"] = original
            except Exception as error:
                results["success"] = False
                results["restore_error"] = str(error)
            finally:
                bus.shutdown()
        Path(report).write_text(json.dumps(results, indent=2), encoding="utf-8")
    return 0 if results["success"] else 1
