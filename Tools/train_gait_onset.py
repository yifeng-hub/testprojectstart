"""Train and replay a causal 30 ms hip-flexion onset detector."""

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path

from train_gait_phase import ENCODER, SPLITS, TAU, np, read_columns

WINDOW_MS = 30
RPM_TO_RAD_S = TAU / 60
ONSET_SPEED = 1.8 * RPM_TO_RAD_S
MIN_PEAK_SPEED = 6 * RPM_TO_RAD_S
MIN_FLEXION_RAD = np.deg2rad(5)
MIN_BOUT_MS = 80
THRESHOLDS = np.linspace(.05, .99, 48)


@dataclass
class Trial:
    name: str
    time_ms: np.ndarray
    x: np.ndarray
    onset: tuple
    standing: bool
    label_mask: np.ndarray | None = None


def runs(mask):
    edges = np.diff(np.r_[False, mask, False].astype(np.int8))
    return zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1))


def onset_times(time_ms, speed, step_ms):
    times = []
    for start, end in runs(speed <= -ONSET_SPEED):
        if start == 0 or end == len(speed) or (end - start) * step_ms < MIN_BOUT_MS:
            continue
        if not np.allclose(np.diff(time_ms[start - 1:end + 1]), step_ms, atol=.1, rtol=0):
            continue
        flexion = speed[start:end]
        if flexion.min() <= -MIN_PEAK_SPEED and -flexion.sum() * step_ms / 1000 >= MIN_FLEXION_RAD:
            times.append(time_ms[start])
    return np.asarray(times)


def encoder_features(time_ms, angles, step_ms):
    intervals = WINDOW_MS // step_ms
    x = np.full((len(time_ms), 2, 2 * intervals), np.nan, dtype=np.float32)
    if len(time_ms) <= intervals:
        return x
    encoder_speed = np.diff(angles, axis=0) * (1000 / step_ms)
    contiguous = np.isclose(np.diff(time_ms), step_ms, atol=.1, rtol=0)
    encoder_speed[~contiguous] = np.nan
    windows = np.lib.stride_tricks.sliding_window_view(encoder_speed, intervals, axis=0)
    for side in (0, 1):
        x[intervals:, side] = windows[:, [side, 1 - side], :].reshape(len(windows), -1)
    return x


def load_public(root, subjects, step_ms):
    trials = []
    skipped = []
    stride = step_ms // 5
    for subject in subjects:
        before = len(trials)
        for exo_path in sorted((root / subject).glob("*/exo.csv")):
            name = subject + "/" + exo_path.parent.name
            standing = exo_path.parent.name.startswith("ST_")
            reference_path = exo_path.with_name("angle.csv")
            if not standing and not reference_path.is_file():
                skipped.append(name)
                continue
            exo = read_columns(exo_path, ("time", *ENCODER[:2]))
            if not standing:
                reference = read_columns(reference_path, ("time", "hip_angle_l", "hip_angle_r"))
                if len(reference) != len(exo) or not np.allclose(reference[:, 0], exo[:, 0], atol=1e-5, rtol=0):
                    raise ValueError(f"Unsynchronized data for {name}")
            exo = exo[::stride]
            time_ms = exo[:, 0] * 1000
            x = encoder_features(time_ms, exo[:, 1:], step_ms)
            if standing:
                onset = (np.empty(0), np.empty(0))
            else:
                speed = np.gradient(reference[:, 1:], .005, axis=0)
                onset = tuple(onset_times(reference[:, 0] * 1000, speed[:, side], 5) for side in (0, 1))
            trials.append(Trial(name, time_ms, x, onset, standing))
        if len(trials) == before or not any(len(t.onset[0]) + len(t.onset[1]) for t in trials[before:]):
            raise ValueError(f"No motion-capture-labeled trials with onsets for {subject}")
    return trials, skipped


def labeled_rows(trials, positive_ms=20):
    x_rows, y_rows = [], []
    for trial in trials:
        for side in (0, 1):
            x = trial.x[:, side]
            valid = np.isfinite(x).all(axis=1)
            if trial.label_mask is not None:
                valid &= trial.label_mask[:, side]
            t = trial.time_ms[valid]
            onsets = trial.onset[side]
            latest = np.searchsorted(onsets, t + .01, side="right") - 1
            positive = np.zeros(len(t), dtype=bool)
            has_previous = latest >= 0
            positive[has_previous] = t[has_previous] - onsets[latest[has_previous]] <= positive_ms + .01
            x_rows.append(x[valid])
            y_rows.append(positive)
    return np.concatenate(x_rows), np.concatenate(y_rows).astype(np.float32)


def sigmoid(x):
    return 1 / (1 + np.exp(-np.clip(x, -30, 30)))


def inference(x, mean, std, weights):
    w1, b1, w2, b2 = weights
    scaled = (x - mean) / std
    return sigmoid(np.maximum(scaled @ w1 + b1, 0) @ w2 + b2)


def batch_train(x, y, weights, rng, hard_negatives=None):
    pos = np.flatnonzero(y == 1)
    neg = np.flatnonzero(y == 0)
    if not len(pos) or not len(neg):
        raise ValueError("Training needs both onset and non-onset windows")
    w1, b1, w2, b2 = weights
    for _ in range(max(30, len(neg) // 192)):
        if hard_negatives is None:
            idx = np.r_[rng.choice(pos, 64), rng.choice(neg, 192)]
        else:
            idx = np.r_[rng.choice(pos, 64), rng.choice(neg, 128), rng.choice(hard_negatives, 64)]
        xb, yb = x[idx], y[idx]
        h = np.maximum(xb @ w1 + b1, 0)
        dz = (sigmoid(h @ w2 + b2) - yb) / len(idx)
        dh = dz[:, None] * w2[None, :] * (h > 0)
        for param, grad in zip(weights, (xb.T @ dh, dh.sum(axis=0), h.T @ dz, dz.sum())):
            param -= .04 * grad


def scored_trials(trials, mean, std, weights):
    return [(trial, inference(trial.x, mean, std, weights)) for trial in trials]


def triggers(trial, scores, threshold, holdoff_ms=0):
    above = scores >= threshold
    crossings = [trial.time_ms[above[:, side] & ~np.r_[False, above[:-1, side]]] for side in (0, 1)]
    if not holdoff_ms:
        return crossings
    events = []
    for side in crossings:
        accepted = []
        for time_ms in side:
            if not accepted or time_ms - accepted[-1] >= holdoff_ms:
                accepted.append(time_ms)
        events.append(np.asarray(accepted))
    return events


def evaluate(scored, threshold, holdoff_ms=0, deadline_ms=30):
    n_onset = n_trigger = n_standing = 0
    judged_rows = total_rows = ignored_triggers = 0
    standing_ms = 0
    match_late_ms = max(80, deadline_ms)
    delays = []
    for trial, scores in scored:
        if trial.standing:
            standing_ms += trial.time_ms[-1] - trial.time_ms[0]
        total_rows += 2 * len(trial.time_ms)
        judged_rows += int(trial.label_mask.sum()) if trial.label_mask is not None else 2 * len(trial.time_ms)
        for side, (onset, predicted) in enumerate(zip(trial.onset, triggers(trial, scores, threshold, holdoff_ms))):
            if trial.label_mask is not None:
                judged = trial.label_mask[np.searchsorted(trial.time_ms, predicted), side]
                ignored_triggers += int((~judged).sum())
                predicted = predicted[judged]
            n_onset += len(onset)
            n_trigger += len(predicted)
            if trial.standing:
                n_standing += len(predicted)
            previous_match = -1
            for ref in onset:
                low = max(previous_match + 1, np.searchsorted(predicted, ref - 30.01))
                if low < len(predicted) and predicted[low] <= ref + match_late_ms + .01:
                    delays.append(float(predicted[low] - ref))
                    previous_match = low
    delays = np.asarray(delays)
    timely_30 = int(np.count_nonzero((delays >= -.01) & (delays <= 30.01)))
    timely = int(np.count_nonzero((delays >= -.01) & (delays <= deadline_ms + .01)))
    early = int(np.count_nonzero(delays < -.01))
    return {
        "reference_onsets": n_onset, "triggers": n_trigger, "matched": len(delays),
        "early_matches": early, "on_time_0_to_30_ms": timely_30, "late_matches": len(delays) - timely - early,
        "deadline_ms": deadline_ms, "match_late_ms": match_late_ms, "on_time_matches": timely,
        "unmatched_triggers": n_trigger - len(delays), "standing_triggers": n_standing,
        "unmatched_pct": round(100 * (n_trigger - len(delays)) / n_trigger, 2) if n_trigger else None,
        "standing_seconds": round(standing_ms / 1000, 2),
        "matched_precision_pct": round(100 * len(delays) / max(1, n_trigger), 2),
        "timely_recall_pct": round(100 * timely / max(1, n_onset), 2),
        "within_25_ms": int(np.count_nonzero((delays >= -.01) & (delays <= 25.01))),
        "unknown_triggers": ignored_triggers, "judged_side_frames": judged_rows, "total_side_frames": total_rows,
        "matched_delay_p50_ms": round(float(np.median(delays)), 2) if len(delays) else None,
        "matched_delay_p90_ms": round(float(np.percentile(delays, 90)), 2) if len(delays) else None,
    }


def objective(m):
    timely = m["on_time_0_to_30_ms"] + .5 * m["early_matches"]
    return 2 * timely / max(1, m["reference_onsets"] + m["triggers"] + m["standing_triggers"])


def train(data, out, rate, epochs, width=16):
    step_ms = 1000 // rate
    sets = {name: load_public(data, subjects, step_ms) for name, subjects in SPLITS.items()}
    train_trials, _ = sets["train"]
    x, y = labeled_rows(train_trials)
    mean, std = x.mean(axis=0), np.maximum(x.std(axis=0), 1e-4)
    x = (x - mean) / std
    rng = np.random.default_rng(42)
    weights = [rng.normal(0, np.sqrt(2 / x.shape[1]), (x.shape[1], width)).astype(np.float32),
               np.zeros(width, np.float32),
               rng.normal(0, np.sqrt(1 / width), width).astype(np.float32), np.zeros((), np.float32)]
    best = None
    best_score = -1
    development = sets["development"][0]
    for epoch in range(epochs):
        batch_train(x, y, weights, rng)
        if (epoch + 1) % 3 == 0 or epoch + 1 == epochs:
            val_scores = scored_trials(development, mean, std, weights)
            threshold = max(THRESHOLDS, key=lambda t: objective(evaluate(val_scores, t)))
            score = objective(evaluate(val_scores, threshold))
            print(f"{rate} Hz, epoch {epoch + 1}: development score {score:.3f}, threshold {threshold:.2f}", flush=True)
            if score > best_score:
                best_score, best = score, (float(threshold), [w.copy() for w in weights])
    threshold, weights = best
    report = {
        "dataset_doi": "10.5061/dryad.8kprr4xsv", "sample_rate_hz": rate,
        "input_window_ms": WINDOW_MS, "input_count_per_side": x.shape[1], "hidden_width": width,
        "parameter_count_shared_between_sides": sum(w.size for w in weights),
        "threshold": threshold, "seed": 42, "epochs": epochs, "training_rows": len(y),
        "positive_training_rows": int(y.sum()), "sets": {},
    }
    for name, (trials, skipped) in sets.items():
        report["sets"][name] = {
            "subjects": list(SPLITS[name]), "trials": len(trials), "without_reference": skipped,
            "all": evaluate(scored_trials(trials, mean, std, weights), threshold),
            "transitions_only": evaluate(scored_trials(
                [t for t in trials if t.name.split("/")[1].startswith(("TR_", "TRA_", "TRB_"))],
                mean, std, weights), threshold),
        }
    out.mkdir(parents=True, exist_ok=True)
    np.savez(out / f"onset_{rate}hz.npz", rate=rate, window_ms=WINDOW_MS, threshold=threshold,
             mean=mean, std=std, **{f"p{i}": w for i, w in enumerate(weights)})
    (out / f"report_{rate}hz.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report["sets"]["test"], indent=2), flush=True)


def replay(observations, model, out):
    with np.load(model) as saved:
        rate = int(saved["rate"])
        if int(saved["window_ms"]) != WINDOW_MS:
            raise ValueError("Unexpected model window")
        threshold = float(saved["threshold"])
        mean, std = saved["mean"], saved["std"]
        weights = [saved[f"p{i}"] for i in range(4)]
    cols = ("time_ms", "left_joint_deg", "right_joint_deg", "left_joint_rpm", "right_joint_rpm")
    samples = read_columns(observations, cols)
    step_ms = 1000 // rate
    time_ms = samples[:, 0]
    if len(time_ms) <= WINDOW_MS // step_ms or not np.isclose(np.median(np.diff(time_ms)), step_ms, atol=.1, rtol=0):
        raise ValueError(f"The capture must contain native {rate} Hz samples")
    x = encoder_features(time_ms, np.deg2rad(samples[:, 1:3]), step_ms)
    speeds = np.pad(samples[:, 3:5], ((2, 2), (0, 0)), mode="edge")
    speeds = np.median(np.lib.stride_tricks.sliding_window_view(speeds, 5, axis=0), axis=2)
    onset = tuple(onset_times(time_ms, speeds[:, side] * RPM_TO_RAD_S, step_ms) for side in (0, 1))
    trial = Trial(observations.stem, time_ms, x, onset, False)
    [(trial, scores)] = scored_trials([trial], mean, std, weights)
    events = triggers(trial, scores, threshold)
    with out.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(("time_ms", "left_score", "right_score", "left_onset_ref", "right_onset_ref",
                         "left_trigger", "right_trigger"))
        writer.writerows(zip(time_ms.astype(int), *scores.T, *(np.isin(time_ms, t) for t in (*onset, *events))))
    report = evaluate([(trial, scores)], threshold)
    out.with_suffix(".json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    trainer = actions.add_parser("train")
    trainer.add_argument("--rate", type=int, choices=(100, 200), default=200)
    trainer.add_argument("--epochs", type=int, default=15)
    trainer.add_argument("--width", type=int, default=16, help="number of hidden units shared between sides")
    trainer.add_argument("--data", type=Path, default=Path(".tmp/gait_public/subset"))
    trainer.add_argument("--out", type=Path, default=Path(".tmp/gait_onset"))
    player = actions.add_parser("replay")
    player.add_argument("observations", type=Path)
    player.add_argument("--model", type=Path, required=True)
    player.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.action == "train":
        if args.epochs < 1:
            parser.error("--epochs must be positive")
        if args.width < 1:
            parser.error("--width must be positive")
        train(args.data, args.out, args.rate, args.epochs, args.width)
    else:
        replay(args.observations, args.model, args.out)


if __name__ == "__main__":
    main()
