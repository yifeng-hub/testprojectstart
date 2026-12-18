"""Read the S2 test firmware's RAM rings without halting or writing to the target."""

import argparse
import csv
import math
import os
import sys
import time
from contextlib import ExitStack
from datetime import datetime, timezone
from json import dumps
from pathlib import Path
from struct import Struct, unpack_from

BASE = 0x20016300
VTOR = 0xE000ED08
APP_BASE = 0x00010000
HEADER = Struct("<10I2i4I")
OBSERVATION = Struct("<9I5fI6i" + "IIIfiiiI" * 2 + "3I")
MIT = Struct("<III24sI")
ABI = (0x53324341, 1, HEADER.size, OBSERVATION.size, 128, MIT.size, 256, 10)
UINT32_MASK = 0xFFFFFFFF
READ_CHUNK_BYTES = 1280
NO_PROGRESS_SECONDS = 3
POLL_SECONDS = 0.025
DEFAULT_GEAR_RATIO = 9.6
LEGACY_JOINT_DIRECTIONS = (-1, 1)
OBSERVATION_FIELDS = (
    "sequence", "time_ms", "flags", "mode", "gear", "control_phase", "posture", "mode_generation",
    "control_ms", "gait_envelope", "left_policy_torque_nm", "right_policy_torque_nm",
    "left_filtered_rpm", "right_filtered_rpm", "imu_ms", "accel_x_mg", "accel_y_mg", "accel_z_mg",
    "gyro_x_mdps", "gyro_y_mdps", "gyro_z_mdps",
) + tuple(
    f"{side}_{field}" for side in ("left", "right") for field in
    ("feedback_ms", "feedback_sequence", "state", "joint_deg", "rotor_mrpm", "current_ca", "load_cnm", "faults")
) + ("vin_mv", "owner", "left_joint_rpm", "right_joint_rpm")
MIT_FIELDS = ("sequence", "time_ms", "can_id", "frame_sequence", "torque_nm", "position_rad",
              "velocity_rad_s", "kp", "kd", "payload_hex")


def observation_row(payload, gear_ratios, joint_directions):
    row = list(OBSERVATION.unpack(payload)[:-1])
    flags = row[2]
    for index in (3, 4, 6, 37):
        if row[index] == UINT32_MASK:
            row[index] = None
    if not flags & (1 << 7):
        row[8:14] = [None] * 6
    if not flags & (1 << 4):
        row[14:21] = [None] * 7
    for side, start in enumerate((21, 29)):
        if not flags & (1 << side):
            row[start:start + 8] = [None] * 8
        elif not flags & (1 << (side + 2)):
            row[start + 6] = None
        rotor_mrpm = row[start + 4]
        row.append(None if rotor_mrpm is None else joint_directions[side] * rotor_mrpm / (1000 * gear_ratios[side]))
    return [None if isinstance(value, float) and not math.isfinite(value) else value for value in row]


def mit_row(payload):
    sequence, time_ms, can_id, frame, _ = MIT.unpack(payload)
    frame_sequence, *values = unpack_from("<H5f", frame, 2)
    return (sequence, time_ms, f"0x{can_id:03X}", frame_sequence, *values, frame.hex())


class RingReader:
    def __init__(self, read, address, size, capacity, head, writer, decode):
        self.read = read
        self.address = address
        self.size = size
        self.capacity = capacity
        self.cursor = head
        self.writer = writer
        self.decode = decode
        self.rows = 0
        self.overwritten = 0
        self.retry_count = 0
        self.last_time = None
        self.first_time = None
        self.max_interval_ms = 0
        self.gaps_over_15_ms = 0
        self.bytes_read = 0

    def drain(self, head):
        pending = (head - self.cursor) & UINT32_MASK
        if pending >= 0x80000000:
            raise RuntimeError("RAM ring head went backwards; the controller may have reset.")
        if pending > self.capacity:
            self.overwritten += pending - self.capacity
            self.cursor = (head - self.capacity) & UINT32_MASK
            pending = self.capacity
        while pending:
            slot = self.cursor % self.capacity
            count = min(pending, self.capacity - slot, READ_CHUNK_BYTES // self.size)
            data = self.read(self.address + slot * self.size, count * self.size)
            self.bytes_read += len(data)
            for offset in range(0, len(data), self.size):
                record = data[offset:offset + self.size]
                expected = (self.cursor + 1) & UINT32_MASK
                first, = unpack_from("<I", record, 0)
                last, = unpack_from("<I", record, self.size - 4)
                if first != expected or last != expected:
                    self.retry_count += 1
                    return
                row = self.decode(record)
                self.writer.writerow(row)
                timestamp = row[1]
                if self.last_time is not None:
                    delta = (timestamp - self.last_time) & UINT32_MASK
                    self.max_interval_ms = max(self.max_interval_ms, delta)
                    self.gaps_over_15_ms += delta > 15
                else:
                    self.first_time = timestamp
                self.last_time = timestamp
                self.cursor = expected
                self.rows += 1
                pending -= 1

    def stats(self):
        return {
            "rows": self.rows, "overwritten": self.overwritten, "read_retries": self.retry_count,
            "first_time_ms": self.first_time, "last_time_ms": self.last_time,
            "max_interval_ms": self.max_interval_ms, "intervals_over_15_ms": self.gaps_over_15_ms,
            "ring_bytes_read": self.bytes_read,
        }


def read_header(read):
    values = HEADER.unpack(read(BASE, HEADER.size))
    if values[:len(ABI)] != ABI:
        raise RuntimeError("Capture ABI missing or incompatible. Program the test capture App first.")
    directions = values[10:12]
    if directions == (0, 0):
        directions = LEGACY_JOINT_DIRECTIONS
    if any(abs(direction) != 1 for direction in directions):
        raise RuntimeError("Invalid joint directions in capture header.")
    return values[8:10], directions


def csv_writer(stack, path, fields):
    writer = csv.writer(stack.enter_context(path.open("x", newline="", encoding="utf-8")))
    writer.writerow(fields)
    return writer


def collect(read, args, output):
    output.mkdir(parents=True, exist_ok=False)
    start = time.monotonic()
    summary = {
        "start_utc": datetime.now(timezone.utc).isoformat(), "label": args.label,
        "swd_mhz": args.mhz, "duration_requested_s": args.seconds,
        "gear_ratios": [args.left_ratio, args.right_ratio],
        "observation_period_ms": ABI[-1], "status": "failed",
    }
    rings = []
    heads = None
    try:
        with ExitStack() as stack:
            heads, joint_directions = read_header(read)
            summary["joint_directions"] = joint_directions
            obs = csv_writer(stack, output / "observations.csv", OBSERVATION_FIELDS)
            gear_ratios = (args.left_ratio, args.right_ratio)
            rings.append(RingReader(read, BASE + HEADER.size, OBSERVATION.size, ABI[4], heads[0], obs,
                                    lambda payload: observation_row(payload, gear_ratios, joint_directions)))
            if not args.no_mit:
                mit = csv_writer(stack, output / "mit.csv", MIT_FIELDS)
                mit_base = BASE + HEADER.size + OBSERVATION.size * ABI[4]
                rings.append(RingReader(read, mit_base, MIT.size, ABI[6], heads[1], mit, mit_row))
            previous_observation = heads[0]
            last_progress = start
            while True:
                heads, current_directions = read_header(read)
                if current_directions != joint_directions:
                    raise RuntimeError("Joint directions changed during capture.")
                for ring, head in zip(rings, heads):
                    ring.drain(head)
                now = time.monotonic()
                if heads[0] != previous_observation:
                    previous_observation = heads[0]
                    last_progress = now
                if now - last_progress > NO_PROGRESS_SECONDS:
                    raise RuntimeError("The controller stopped updating the observation ring.")
                if now - start >= args.seconds:
                    break
                time.sleep(min(POLL_SECONDS, max(0, args.seconds - (now - start))))
            summary["status"] = "complete"
    except KeyboardInterrupt:
        summary["status"] = "stopped"
    except Exception as failure:
        summary["error"] = str(failure)
        raise
    finally:
        summary["duration_s"] = round(time.monotonic() - start, 3)
        for name, ring, head in zip(("observations", "mit"), rings, heads or ()):
            stats = ring.stats()
            stats["unread_at_stop"] = (head - ring.cursor) & UINT32_MASK
            stats["rows_per_second"] = round(ring.rows / max(summary["duration_s"], 0.001), 2)
            summary[name] = stats
            if summary["status"] == "complete" and (ring.overwritten or stats["unread_at_stop"]):
                summary["status"] = "incomplete"
        if summary["status"] == "complete" and not rings[0].rows:
            summary["status"] = "incomplete"
        report = dumps(summary, ensure_ascii=False, allow_nan=False, indent=2)
        (output / "summary.json").write_text(report + "\n", encoding="utf-8")
        print(report)
    return summary["status"] in ("complete", "stopped")


def locate_pack(explicit):
    supplied = explicit or os.environ.get("S2_SWD_PACK")
    if supplied:
        path = Path(supplied).expanduser().resolve()
        if path.is_file():
            return path
        raise RuntimeError(f"NXP MCXA175 DFP does not exist: {path}")
    directory = Path(os.environ.get("LOCALAPPDATA", "")) / "Arm" / "Packs" / ".Download"
    candidates = list(directory.glob("NXP.MCXA175_DFP.*.pack"))
    if not candidates:
        raise RuntimeError("NXP MCXA175 DFP was not found. Set S2_SWD_PACK or pass --pack.")
    return max(candidates, key=lambda path: path.stat().st_mtime).resolve()


def positive_number(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("expected a positive finite number")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=positive_number, default=60, help="capture duration (default 60)")
    parser.add_argument("--mhz", type=positive_number, default=2, help="SWD clock in MHz (default 2)")
    parser.add_argument("--label", default="", help="session label (subject/session, trial or condition)")
    parser.add_argument("--out", type=Path, help="new directory for CSV and quality report")
    parser.add_argument("--pack", help="NXP MCXA175 DFP pack path")
    parser.add_argument("--probe", default=os.environ.get("S2_SWD_PROBE"), help="CMSIS-DAP probe serial")
    parser.add_argument("--no-mit", action="store_true", help="only read the 100 Hz observation ring")
    parser.add_argument("--left-ratio", type=positive_number, default=DEFAULT_GEAR_RATIO, help="left gear ratio (default 9.6)")
    parser.add_argument("--right-ratio", type=positive_number, default=DEFAULT_GEAR_RATIO, help="right gear ratio (default 9.6)")
    args = parser.parse_args()
    output = args.out or Path(".tmp/captures") / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    try:
        from pyocd.core.helpers import ConnectHelper
        from pyocd.core.session import Session

        probes = ConnectHelper.get_all_connected_probes(blocking=False, unique_id=args.probe)
        if len(probes) != 1:
            raise RuntimeError("Expected one matching CMSIS-DAP probe. Use --probe if multiple are attached.")
        options = {
            "connect_mode": "attach", "dap_protocol": "swd", "frequency": int(args.mhz * 1_000_000),
            "resume_on_disconnect": False, "auto_unlock": False, "no_config": True,
            "pack.debug_sequences.enable": True, "user_script": os.devnull,
            "cmsis_dap.limit_packets": True, "cmsis_dap.deferred_transfers": False,
            "target_override": "MCXA175VLH", "pack": str(locate_pack(args.pack)),
        }
        with Session(probes[0], options=options) as session:
            target = session.target
            if target.read32(VTOR) != APP_BASE:
                raise RuntimeError("The target is not running the S2 mainboard App.")

            def read(address, size):
                data = bytes(target.read_memory_block8(address, size))
                if len(data) != size:
                    raise RuntimeError("Short SWD read.")
                return data

            read_header(read)
            print(f"Capturing to {output.resolve()}", flush=True)
            return 0 if collect(read, args, output) else 2
    except Exception as failure:
        print(f"Capture failed: {failure}", file=sys.stderr)
        if "already open" in str(failure).casefold():
            print("The SWD probe could not be opened. Disconnect S2 Console SWD and close any Keil debug "
                  "session or other pyOCD capture, then retry.", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
