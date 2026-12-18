"""Train a small causal gait-phase model from the public hip-exoskeleton trials."""
import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
import csv
import json
from pathlib import Path

import numpy as np

ENCODER = ("enc_angle_l", "enc_angle_r", "enc_velo_l", "enc_velo_r")
IMU = tuple(f"pelvis_{quantity}_{axis}" for quantity in ("accel", "gyro") for axis in "xyz")
PHASES = ("gp_hs_l", "gp_hs_r", "gp_to_l", "gp_to_r")
LAGS = np.array([0, 3, 6, 9, 12, 18, 24])
TAU = 2 * np.pi
SPLITS = {
    "train": ("AB10", "AB11", "AB12", "AB30", "AB31", "AB32"),
    "development": ("AB13", "AB33"),
    "test": ("AB14", "AB34"),
}


def read_columns(path, columns):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.reader(stream)
        header = next(reader)
        indices = [header.index(column) for column in columns]
        return np.array([[float(row[i]) if row[i] else np.nan for i in indices]
                         for row in reader if row], dtype=np.float64).reshape(-1, len(columns))


def features(raw):
    # Each row uses only the present and past. Differences cancel encoder zero offsets.
    positions = raw[:, :2]
    anchor = np.arange(LAGS[-1], len(raw))
    history = anchor[:, None] - LAGS
    delta = positions[anchor, None, :] - positions[history]
    motion = np.column_stack((raw[:, 2:4], np.linalg.norm(raw[:, 4:7], axis=1) - 9.80665,
                              np.linalg.norm(raw[:, 7:10], axis=1)))
    return np.concatenate((delta, motion[history]), axis=2).reshape(len(anchor), len(LAGS) * 6)


def load_trial(directory):
    sensors = read_columns(directory / "exo.csv", ("time", *ENCODER, *IMU))
    sample = np.arange(0, len(sensors), 2)
    if len(sample) <= LAGS[-1]:
        return None
    X = sensors[sample, 1:].copy()
    # S2 publishes raw IMU about every 30 ms. Keep only the latest available sample.
    X[:, 4:] = X[(np.arange(len(X)) // 3) * 3, 4:]
    x = features(X)
    phase = np.full((len(x), len(PHASES)), np.nan)
    standing = directory.name.startswith("ST_")
    if not standing:
        labels = read_columns(directory / "gp.csv", ("time", *PHASES))
        if len(labels) != len(sensors) or not np.allclose(labels[:, 0], sensors[:, 0], rtol=0, atol=1e-5):
            raise ValueError(f"Unsynchronized trial {directory}")
        indices = sample[LAGS[-1]:]
        phase = labels[indices, 1:]
        previous = labels[indices - 1, 1:]
        progress = (phase - previous + 0.5) % 1 - 0.5
        valid_phase = (phase >= 0) & (phase <= 1) & (previous >= 0) & (previous <= 1)
        # Some transition recordings hold the phase at zero outside the annotated stride.
        phase[~valid_phase | (progress <= 1e-6) | (progress > 0.02)] = np.nan
    have_phase = np.isfinite(phase).any(axis=1)
    good_time = np.isclose(np.diff(sensors[sample, 0]), 0.01, atol=0.001)
    contiguous = np.lib.stride_tricks.sliding_window_view(good_time, LAGS[-1]).all(axis=1)
    keep = np.isfinite(x).all(axis=1) & contiguous & (standing | have_phase)
    if not np.any(keep):
        return None
    y = np.column_stack((np.cos(TAU * phase), np.sin(TAU * phase),
                         np.full(len(x), float(not standing))))
    return x[keep].astype(np.float32), y[keep].astype(np.float32)


def load_set(root, subjects):
    counts = {}
    all_x, all_y = [], []
    for subject in subjects:
        trials = {}
        for directory in sorted((root / subject).glob("*")):
            if not (directory / "exo.csv").is_file():
                continue
            if not directory.name.startswith("ST_") and not (directory / "gp.csv").is_file():
                continue
            result = load_trial(directory)
            if result is not None:
                trials[directory.name] = result
        if not trials:
            raise ValueError(f"No labeled samples for {subject}")
        x, y = map(np.concatenate, zip(*trials.values()))
        all_x.append(x)
        all_y.append(y)
        counts[subject] = {"trials": len(trials), "phase_rows": int(y[:, -1].sum()),
                           "standing_rows": int((y[:, -1] == 0).sum()), "trial_names": list(trials)}
    x, y = np.concatenate(all_x), np.concatenate(all_y)
    if len(np.unique(y[:, -1])) != 2:
        raise ValueError(f"Need both walking and standing labels in {subjects}")
    return x, y, counts


def forward(x, weights):
    h1 = np.maximum(x @ weights[0] + weights[1], 0)
    h2 = np.maximum(h1 @ weights[2] + weights[3], 0)
    return h1, h2, h2 @ weights[4] + weights[5]


def metrics(y, pred):
    count = len(PHASES)
    phase = (np.arctan2(pred[:, count:2 * count], pred[:, :count]) / TAU) % 1
    target = (np.arctan2(y[:, count:2 * count], y[:, :count]) / TAU) % 1
    error = np.abs((phase - target + 0.5) % 1 - 0.5) * 100
    standing = y[:, -1] == 0
    result = {name: {
        "mae_pct_cycle": float(np.nanmean(error[:, i])),
        "p95_pct_cycle": float(np.nanpercentile(error[:, i], 95)),
        "rows": int(np.isfinite(error[:, i]).sum()),
    } for i, name in enumerate(PHASES)}
    result["standing_false_walk_pct"] = float((pred[standing, -1] >= 0).mean() * 100)
    result["walking_recall_pct"] = float((pred[~standing, -1] >= 0).mean() * 100)
    return result


def fit(x, y, val_x, val_y, epochs, rng):
    shape = (x.shape[1], 48, 24, y.shape[1])
    weights = [parameter for i, j in zip(shape, shape[1:]) for parameter in
               (rng.normal(0, np.sqrt(2 / i), (i, j)).astype(np.float32), np.zeros(j, dtype=np.float32))]
    m = [np.zeros_like(w) for w in weights]
    v = [np.zeros_like(w) for w in weights]
    activity_weight = np.bincount(y[:, -1].astype(int))
    step, best_score = 0, np.inf
    best = None
    for epoch in range(epochs):
        permutation = rng.permutation(len(x))
        for start in range(0, len(x), 512):
            batch = permutation[start:start + 512]
            xb, yb = x[batch], y[batch]
            h1, h2, pred = forward(xb, weights)
            phase_mask = np.isfinite(yb[:, :-1])
            delta = np.empty_like(pred)
            delta[:, :-1] = np.where(phase_mask, pred[:, :-1] - np.nan_to_num(yb[:, :-1]), 0) / max(1, phase_mask.sum())
            prob = 1 / (1 + np.exp(-np.clip(pred[:, -1], -30, 30)))
            delta[:, -1] = (prob - yb[:, -1]) * (0.15 * len(y) / activity_weight[yb[:, -1].astype(int)]) / len(batch)
            second = (delta @ weights[4].T) * (h2 > 0)
            first = (second @ weights[2].T) * (h1 > 0)
            grads = [xb.T @ first, first.sum(axis=0), h1.T @ second, second.sum(axis=0), h2.T @ delta, delta.sum(axis=0)]
            step += 1
            for i, gradient in enumerate(grads):
                m[i] = 0.9 * m[i] + 0.1 * gradient
                v[i] = 0.999 * v[i] + 0.001 * gradient ** 2
                weights[i] -= 0.001 * (m[i] / (1 - 0.9 ** step)) / (np.sqrt(v[i] / (1 - 0.999 ** step)) + 1e-8)
        report = metrics(val_y, forward(val_x, weights)[2])
        score = np.mean([report[name]["mae_pct_cycle"] for name in PHASES])
        score += 0.1 * (report["standing_false_walk_pct"] + 100 - report["walking_recall_pct"])
        if score < best_score:
            best_score = score
            best = [w.copy() for w in weights]
        if (epoch + 1) % 5 == 0:
            print(f"epoch {epoch + 1}: development score {score:.3f}", flush=True)
    return best, best_score


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path(".tmp/gait_public/subset"))
    parser.add_argument("--out", type=Path, default=Path(".tmp/gait_model"))
    parser.add_argument("--epochs", type=int, default=30)
    parser.add_argument("--exclude-subject", action="append", default=[], choices=sum(SPLITS.values(), ()))
    args = parser.parse_args()
    if args.epochs < 1:
        parser.error("--epochs must be positive")
    sets = {name: load_set(args.data, tuple(subject for subject in subjects if subject not in args.exclude_subject))
            for name, subjects in SPLITS.items()}
    x, y, _ = sets["train"]
    mean = x.mean(axis=0)
    std = np.maximum(x.std(axis=0), 1e-4)
    dev_x, dev_y, _ = sets["development"]
    weights, score = fit((x - mean) / std, y, (dev_x - mean) / std, dev_y, args.epochs, np.random.default_rng(42))
    args.out.mkdir(parents=True, exist_ok=True)
    np.savez(args.out / "gait_phase.npz", mean=mean, std=std, lags=LAGS,
             rate_hz=100, phases=np.asarray(PHASES), **{f"p{i}": w for i, w in enumerate(weights)})
    report = {"dataset_doi": "10.5061/dryad.8kprr4xsv", "epochs": args.epochs, "seed": 42,
              "parameter_count": sum(w.size for w in weights), "development_score": score,
              "splits": {name: {"subjects": counts, "metrics": metrics(ys, forward((xs - mean) / std, weights)[2])}
                         for name, (xs, ys, counts) in sets.items()}}
    text = json.dumps(report, indent=2, allow_nan=False)
    (args.out / "report.json").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
