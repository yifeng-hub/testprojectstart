"""Fetch selected trial CSVs from the public Molinaro ZIPs using HTTP ranges."""
import argparse
import io
import re
import struct
import subprocess
import time
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

SOURCE = "https://zenodo.org/records/10849318/files/"
SUBJECTS = ("AB10", "AB11", "AB12", "AB13", "AB14", "AB30", "AB31", "AB32", "AB33", "AB34")
EXTRA_SUBJECTS = tuple(f"AB{n:02d}" for n in range(15, 23))
KINDS = {"LG": 5, "ST": 2, "TR": 2, "TRA": 1, "TRB": 1}


def read_range(url, span):
    for attempt in range(3):
        response = subprocess.run(
            ["curl", "-fsSL", "--max-time", "75", "-r", span,
             "-w", "\n%{response_code} %header{content-range}", url],
            capture_output=True,
        )
        if response.returncode == 0:
            break
        if attempt < 2:
            time.sleep(2 ** attempt)
    if response.returncode != 0:
        raise RuntimeError(f"{url} range {span}: {response.stderr.decode(errors='replace').strip()}")
    data, _, trailer = response.stdout.rpartition(b"\n")
    match = re.fullmatch(rb"206 bytes (\d+)-(\d+)/(\d+)", trailer)
    if not match:
        raise RuntimeError(f"Expected HTTP range response from {url}, got {trailer!r}")
    first, last, total = map(int, match.groups())
    if not span.startswith("-") and span != f"{first}-{last}":
        raise RuntimeError(f"Requested {span}, got {trailer!r}")
    if len(data) != last - first + 1:
        raise RuntimeError("Short HTTP range response")
    return first, total, data


def members(url):
    first, total, tail = read_range(url, "-4096")
    end = tail.rfind(b"PK\x05\x06")
    if end < 0:
        raise RuntimeError("ZIP central directory footer not found")
    central_size, central_start = struct.unpack_from("<II", tail, end + 12)
    if central_start + central_size != first + end:
        raise RuntimeError("Unexpected ZIP directory layout")
    start, _, directory = read_range(url, f"{central_start}-{total - 1}")
    with zipfile.ZipFile(io.BytesIO(directory)) as archive:
        return start, archive.infolist()


def extract_csv(chunk, start, info):
    offset = info.header_offset - start
    signature, = struct.unpack_from("<I", chunk, offset)
    if signature != 0x04034B50:
        raise RuntimeError(f"Missing ZIP entry header for {info.filename}")
    name_size, extra_size = struct.unpack_from("<HH", chunk, offset + 26)
    payload = offset + 30 + name_size + extra_size
    raw = chunk[payload:payload + info.compress_size]
    if info.compress_type == zipfile.ZIP_DEFLATED:
        raw = zlib.decompress(raw, -15)
    elif info.compress_type != zipfile.ZIP_STORED:
        raise RuntimeError(f"Unknown ZIP compression scheme {info.compress_type}")
    if len(raw) != info.file_size or zlib.crc32(raw) != info.CRC:
        raise RuntimeError(f"ZIP checksum failed for {info.filename}")
    return raw


def read_entry_range(url, low, high, chunked):
    if not chunked:
        start, _, payload = read_range(url, f"{low}-{high}")
        return start, payload
    limit = 168000
    chunks = []
    for start in range(low, high + 1, limit):
        end = min(start + limit - 1, high)
        _, _, payload = read_range(url, f"{start}-{end}")
        chunks.append(payload)
    return low, b"".join(chunks)


def download_subject(root, subject, with_hip_reference=False):
    extra = subject in EXTRA_SUBJECTS
    url = (f"https://zenodo.org/api/records/10849318/files/{subject}.zip/content"
           if extra else f"{SOURCE}{subject}.zip")
    base, infos = members(url)
    trials = {}
    for info in infos:
        parts = Path(info.filename).parts
        if len(parts) == 3 and parts[0] == subject and parts[2] in ("exo.csv", "gp.csv", "angle.csv"):
            info.header_offset += base
            trials.setdefault(parts[1], {})[parts[2]] = info
    selected = []
    # Treadmill clips in the later sessions are much longer than the overground clips.
    limits = {"ST": 1, "LG": 1, "TR": 1} if int(subject[2:]) >= 30 else KINDS
    for kind, limit in limits.items():
        choices = sorted(name for name, files in trials.items()
                         if name.startswith(kind + "_") and "exo.csv" in files and (kind == "ST" or "gp.csv" in files))
        if extra:
            if kind != "LG":
                continue
            first_by_speed = {}
            for name in choices:
                if "angle.csv" in trials[name]:
                    first_by_speed.setdefault(name.split("_")[2], name)
            speeds = list(first_by_speed.values())
            if speeds:
                selected.extend(dict.fromkeys((speeds[0], speeds[len(speeds) // 2], speeds[-1])))
            continue
        if kind == "LG" and limit == 1:
            choices = sorted(choices, key=lambda name: not (root / subject / name / "exo.csv").exists())[:1]
        elif len(choices) > limit:
            choices = [choices[i * len(choices) // limit] for i in range(limit)]
        selected.extend(choices)
    if not any(name.startswith("LG_") for name in selected):
        raise RuntimeError(f"No usable walking trials for {subject}")
    for name in selected:
        files = {file: info for file, info in trials[name].items() if file != "angle.csv"}
        output = root / subject / name
        if all((output / file).is_file() for file in files):
            continue
        low = min(info.header_offset for info in files.values())
        high = max(info.header_offset + 30 + len(info.filename.encode()) + 256 + info.compress_size
                   for info in files.values())
        start, chunk = read_entry_range(url, low, high, extra)
        output.mkdir(parents=True, exist_ok=True)
        for filename, info in files.items():
            (output / filename).write_bytes(extract_csv(chunk, start, info))
    if with_hip_reference:
        for name, files in trials.items():
            output = root / subject / name
            info = files.get("angle.csv")
            if name.startswith("ST_") or info is None or not (output / "exo.csv").is_file():
                continue
            destination = output / "angle.csv"
            if not destination.is_file():
                end = info.header_offset + 30 + len(info.filename.encode()) + 256 + info.compress_size
                start, chunk = read_entry_range(url, info.header_offset, end, extra)
                destination.write_bytes(extract_csv(chunk, start, info))
    return subject, len(selected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path(".tmp/gait_public/subset"))
    parser.add_argument("--subjects", nargs="+", choices=SUBJECTS + EXTRA_SUBJECTS, default=SUBJECTS)
    parser.add_argument("--with-hip-reference", action="store_true", help="also fetch motion-capture hip angles")
    args = parser.parse_args()
    with ThreadPoolExecutor(max_workers=8) as pool:
        futures = {pool.submit(download_subject, args.out, subject, args.with_hip_reference): subject
                   for subject in args.subjects}
        for future in as_completed(futures):
            subject, count = future.result()
            print(f"{subject}: {count} trials", flush=True)


if __name__ == "__main__":
    main()
