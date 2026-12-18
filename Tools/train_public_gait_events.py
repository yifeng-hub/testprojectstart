"""Relabel and benchmark 200 Hz onset detection using only public gait data."""

import argparse
import csv
import json
from pathlib import Path

from compare_gait_onset import Recording, build_features, fit, rank
from train_gait_onset import RPM_TO_RAD_S, Trial, encoder_features, evaluate, inference, runs
from train_gait_phase import ENCODER, IMU, SPLITS, np, read_columns

PUBLIC_SPLITS = {
    "train": SPLITS["train"] + ("AB19", "AB20", "AB21", "AB22"),
    "development": SPLITS["development"],
    "previous_test": SPLITS["test"],
    "new_test": ("AB15", "AB16", "AB17", "AB18"),
}
PERIOD_MS = 5
MAX_HIP_TO_OFF_MS = 200
HIP_START_RAD_S = 1.2 * RPM_TO_RAD_S
MIN_HIP_TRAVEL_RAD = np.deg2rad(2.5)
CONFIRM_ROWS = 12
TRAVEL_ROWS = 30
CONFIGS = ((30, False), (120, False), (240, False), (240, True))


def toe_start_rows(phase):
    progress = phase[1:] - phase[:-1]
    start = (phase[:-1] == 0) & (progress > 0) & (progress <= .08)
    return np.flatnonzero(start)


def hip_start_rows(hip_angle):
    velocity = np.gradient(hip_angle, PERIOD_MS / 1000)
    starts = []
    for start, end in runs(velocity <= -HIP_START_RAD_S):
        if not start or end - start < CONFIRM_ROWS:
            continue
        stop = min(end - 1, start + TRAVEL_ROWS)
        if hip_angle[start] - hip_angle[stop] >= MIN_HIP_TRAVEL_RAD:
            starts.append(start)
    return np.asarray(starts, dtype=int)


def align_hip_to_stride(time_ms, toe_rows, hip_rows):
    hip_for_stride = []
    available = set(hip_rows.tolist())
    for toe in toe_rows:
        nearby = [hip for hip in available if abs(time_ms[hip] - time_ms[toe]) <= MAX_HIP_TO_OFF_MS]
        if nearby:
            chosen = min(nearby, key=lambda hip: (abs(time_ms[hip] - time_ms[toe]), hip))
            available.remove(chosen)
            hip_for_stride.append(chosen)
        else:
            hip_for_stride.append(None)
    return hip_for_stride


def check_sync(times, path, expected):
    if len(times) != len(expected) or not np.allclose(times, expected, rtol=0, atol=1e-5):
        raise ValueError(f"Unsynchronized public recording: {path}")


def read_trial(path, split):
    root = path.parent
    standing = root.name.startswith("ST_")
    raw = read_columns(path, ("time", *ENCODER[:2], *IMU))
    if len(raw) <= 240 // PERIOD_MS:
        raise ValueError(f"Public recording too short: {path}")
    time_ms = raw[:, 0] * 1000
    if not np.allclose(np.diff(time_ms), PERIOD_MS, atol=.1, rtol=0):
        raise ValueError(f"Unexpected time grid in {path}")
    trial_name = f"{root.parent.name}/{root.name}"
    masks = {task: np.ones((len(raw), 2), dtype=bool) for task in ("hip_onset", "toe_off")}
    refs = {task: (np.empty(0), np.empty(0)) for task in masks}
    rows = []
    if not standing:
        hip_path, gp_path = root / "angle.csv", root / "gp.csv"
        hip = read_columns(hip_path, ("time", "hip_angle_l", "hip_angle_r"))
        gp = read_columns(gp_path, ("time", "gp_to_l", "gp_to_r"))
        check_sync(hip[:, 0], hip_path, raw[:, 0])
        check_sync(gp[:, 0], gp_path, raw[:, 0])
        for name in refs:
            refs[name] = []
        for side, label in enumerate(("left", "right")):
            phase = gp[:, 1 + side]
            toe_rows = toe_start_rows(phase)
            hip_rows = hip_start_rows(hip[:, 1 + side])
            hip_for_stride = align_hip_to_stride(time_ms, toe_rows, hip_rows)
            known = np.isfinite(phase) & (phase >= 0) & (phase <= 1)
            # Include the preceding frames when a labeled stride begins at toe-off.
            for row in toe_rows:
                known |= abs(time_ms - time_ms[row]) <= MAX_HIP_TO_OFF_MS
            masks["toe_off"][:, side] = known
            # A phase run's final frame can indicate the next toe event without an
            # ensuing phase-zero marker. Do not score its timing as a missing event.
            for start, stop in runs(np.isfinite(phase) & (phase >= 0) & (phase <= 1)):
                last = stop - 1
                if phase[last] >= .98 and not np.any(abs(time_ms[toe_rows] - time_ms[last]) <= 10):
                    known[abs(time_ms - time_ms[last]) <= MAX_HIP_TO_OFF_MS] = False
            hip_known = known.copy()
            for toe, onset in zip(toe_rows, hip_for_stride):
                if onset is None:
                    hip_known[abs(time_ms - time_ms[toe]) <= MAX_HIP_TO_OFF_MS] = False
                rows.append((split, trial_name, label, round(float(time_ms[toe]), 3),
                             "" if onset is None else round(float(time_ms[onset]), 3),
                             "unresolved" if onset is None else "matched"))
            confirmed = np.array([i for i in hip_for_stride if i is not None], dtype=int)
            # Overlapping edge exclusions are uncommon; keep the accepted event and the
            # same latency neighborhood used by the evaluator.
            for index in confirmed:
                hip_known[(time_ms >= time_ms[index] - 30) & (time_ms <= time_ms[index] + 80)] = True
            masks["toe_off"][:, side] = known
            masks["hip_onset"][:, side] = hip_known
            refs["toe_off"].append(time_ms[toe_rows])
            refs["hip_onset"].append(time_ms[confirmed])
    # Model input comes from the encoder / IMU. Reference labels use separate files.
    imu = raw[(np.arange(len(raw)) // 6) * 6, 3:]
    recordings = {task: Recording(Trial(trial_name, time_ms, None, tuple(refs[task]), standing, mask),
                                  raw[:, 1:3], imu) for task, mask in masks.items()}
    return recordings, rows


def load_public_only(data):
    sets = {}
    events = []
    cohort = {}
    for name, subjects in PUBLIC_SPLITS.items():
        sets[name] = {"hip_onset": [], "toe_off": []}
        cohort[name] = []
        for subject in subjects:
            files = sorted((data / subject).glob("*/exo.csv"))
            available = [p for p in files if p.parent.name.startswith("ST_") or
                         all(p.with_name(n).is_file() for n in ("angle.csv", "gp.csv"))]
            if not available:
                print(f"{name}: no complete public trials for {subject}", flush=True)
                continue
            cohort[name].append(subject)
            for path in available:
                recordings, labels = read_trial(path, name)
                for task, recording in recordings.items():
                    sets[name][task].append(recording)
                events.extend(labels)
        if not sets[name]["hip_onset"]:
            raise ValueError(f"No complete public trials in {name}")
    return sets, events, cohort


def score(trials, model, threshold, holdoff):
    mean, std, weights = model
    predictions = [(trial, inference(trial.x, mean, std, weights)) for trial in trials]
    return evaluate(predictions, threshold, holdoff)


def stand_and_track(trials, model, threshold, holdoff):
    return {"all": score(trials, model, threshold, holdoff),
            "transition": score([t for t in trials if t.name.split("/")[-1].startswith(("TR_", "TRA_", "TRB_"))],
                                model, threshold, holdoff)}


def legacy_result(sets, old_path):
    if old_path is None or not old_path.is_file():
        return None
    with np.load(old_path) as saved:
        model = saved["mean"], saved["std"], [saved[f"p{i}"] for i in range(4)]
        threshold = float(saved["threshold"])
        if int(saved["rate"]) != 200 or model[0].size != 12:
            raise ValueError("Legacy comparator must be the native 200 Hz, 30 ms encoder model")
    result = {}
    for split, tasks in sets.items():
        if split in ("train", "development"):
            continue
        trials = []
        for r in tasks["hip_onset"]:
            t = r.trial
            x = encoder_features(t.time_ms, r.angles, PERIOD_MS)
            trials.append(Trial(t.name, t.time_ms, x, t.onset, t.standing, t.label_mask))
        result[split] = stand_and_track(trials, model, threshold, 0)
    return result


def run_task(task, sets, output, epochs):
    results = []
    for history, imu in CONFIGS:
        name = f"{history}ms_{'encoder_imu' if imu else 'encoder'}"
        trials = {split: [build_features(r, PERIOD_MS, history, imu) for r in samples[task]]
                  for split, samples in sets.items()}
        (threshold, holdoff, development), model = fit(trials["train"], trials["development"], 32, epochs, True)
        results.append({"name": name, "history_ms": history, "imu": imu, "threshold": threshold, "holdoff_ms": holdoff,
                        "development": development, "tests": {split: stand_and_track(values, model, threshold, holdoff)
                                                             for split, values in trials.items() if "test" in split}})
        mean, std, weights = model
        np.savez(output / f"{task}_{name}.npz", rate=200, history_ms=history, use_imu=imu,
                 threshold=threshold, holdoff_ms=holdoff, mean=mean, std=std,
                 **{f"p{i}": w for i, w in enumerate(weights)})
        print(f"{task} {name}: development {development['unmatched_pct']}% unmatched, "
              f"{development['timely_recall_pct']}% on time", flush=True)
    return {"selected_on_development": max(results, key=lambda row: rank(row["development"]))["name"],
            "candidates": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path(".tmp/gait_public/subset"))
    parser.add_argument("--out", type=Path, default=Path(".tmp/gait_onset/public_relabel"))
    parser.add_argument("--legacy", type=Path, default=Path(".tmp/gait_onset/width_sweep/w128/onset_200hz.npz"))
    parser.add_argument("--epochs", type=int, default=12)
    args = parser.parse_args()
    if args.epochs < 1:
        parser.error("--epochs must be positive")
    args.out.mkdir(parents=True, exist_ok=True)
    sets, labels, cohort = load_public_only(args.data)
    print(json.dumps(cohort), flush=True)
    with (args.out / "public_events.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("split", "trial", "side", "public_toe_off_ms", "mocap_hip_start_ms", "hip_status"))
        writer.writerows(labels)
    report = {"dataset_doi": "10.5061/dryad.8kprr4xsv", "participants": cohort,
              "trials": {split: len(tasks["hip_onset"]) for split, tasks in sets.items()},
              "epoch_limit": args.epochs, "sample_rate_hz": 200,
              "legacy_on_revised_hip_labels": legacy_result(sets, args.legacy), "models": {}}
    for task in ("hip_onset", "toe_off"):
        report["models"][task] = run_task(task, sets, args.out, args.epochs)
        (args.out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
