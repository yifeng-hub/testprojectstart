"""Compare gait-onset candidates on public subjects and held-out S2 capture logs."""

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path

from train_gait_onset import (
    RPM_TO_RAD_S, Trial, batch_train, evaluate, inference, labeled_rows, onset_times, runs, triggers,
)
from train_gait_phase import ENCODER, IMU, SPLITS, np, read_columns

CONTEXTS = ((30, False), (120, False), (240, False), (120, True), (240, True))
THRESHOLDS = np.r_[np.linspace(.30, .96, 34), [.97, .98, .99, .995, .999, .9995]]
HOLDOFF_MS = (0, 160, 260)
MIN_TRIGGERS = 20
TARGET_UNMATCHED_PCT = 10.0
REFERENCE_GAP_MS = 1500


@dataclass
class Recording:
    trial: Trial
    angles: np.ndarray
    imu: np.ndarray
    stationary: np.ndarray | None = None
    feedback_speed: np.ndarray | None = None


def load_public(data, subjects, step_ms):
    result = []
    for subject in subjects:
        start = len(result)
        for exo in sorted((data / subject).glob("*/exo.csv")):
            standing = exo.parent.name.startswith("ST_")
            reference_file = exo.with_name("angle.csv")
            if not standing and not reference_file.is_file():
                continue
            raw = read_columns(exo, ("time", *ENCODER[:2], *IMU))
            time_ms = raw[::step_ms // 5, 0] * 1000
            if standing:
                onsets = (np.empty(0), np.empty(0))
            else:
                reference = read_columns(reference_file, ("time", "hip_angle_l", "hip_angle_r"))
                if len(reference) != len(raw) or not np.allclose(reference[:, 0], raw[:, 0], atol=1e-5, rtol=0):
                    raise ValueError(f"Unsynchronized reference in {exo.parent}")
                velocity = np.gradient(reference[:, 1:], .005, axis=0)
                onsets = tuple(onset_times(reference[:, 0] * 1000, v, 5) for v in velocity.T)
            # The S2 IMU publishes about every 30 ms. Preserve causal sample-and-hold.
            indices = np.arange(0, len(raw), step_ms // 5)
            imu = raw[(indices // 6) * 6, 3:]
            result.append(Recording(Trial(f"{subject}/{exo.parent.name}", time_ms, None, onsets, standing),
                                    raw[indices, 1:3], imu))
        if not any(any(len(side) for side in r.trial.onset) for r in result[start:]):
            raise ValueError(f"No usable labeled onsets for {subject}")
    return result


def load_s2(path):
    cols = ("time_ms", "left_joint_deg", "right_joint_deg", "left_joint_rpm", "right_joint_rpm",
            "control_phase", "owner", "left_state", "right_state",
            "accel_x_mg", "accel_y_mg", "accel_z_mg", "gyro_x_mdps", "gyro_y_mdps", "gyro_z_mdps")
    rows = read_columns(path, cols)
    time_ms = rows[:, 0]
    if not np.isclose(np.median(np.diff(time_ms)), 10):
        raise ValueError(f"Expected a native 100 Hz S2 recording in {path}")
    safe = (rows[:, 5] == 0) & (rows[:, 6] == 0) & (rows[:, 7:9] == 2).all(axis=1)
    if not safe.all():
        raise ValueError(f"Unexpected motor enable or missing motor feedback in {path}")
    padded = np.pad(rows[:, 3:5], ((2, 2), (0, 0)), mode="edge")
    speeds = np.median(np.lib.stride_tricks.sliding_window_view(padded, 5, axis=0), axis=2)
    onsets = tuple(onset_times(time_ms, v * RPM_TO_RAD_S, 10) for v in speeds.T)
    quiet = np.zeros(len(rows), dtype=bool)
    for start, stop in runs((abs(rows[:, 3:5]) < .6).all(axis=1)):
        if time_ms[stop-1] - time_ms[start] >= 1000:
            quiet[start:stop] = True
    imu = rows[:, 9:] * np.array([9.80665 / 1000] * 3 + [np.pi / 180000] * 3)
    return Recording(Trial(path.parent.name, time_ms, None, onsets, not any(map(len, onsets))),
                     np.deg2rad(rows[:, 1:3]), imu, quiet, rows[:, 3:5])


def velocity_span(angles, anchor, near, far, step_ms):
    return ((angles[anchor - near // step_ms] - angles[anchor - far // step_ms])
            * (1000 / (far - near)))


def build_features(recording, step_ms, history_ms, use_imu):
    t = recording.trial.time_ms
    stride = history_ms // step_ms
    anchor = np.arange(stride, len(t))
    if len(anchor) == 0:
        raise ValueError(f"Recording too short for feature window: {recording.trial.name}")
    intervals = [(0, 10), (0, 20), (0, 30), (10, 30)]
    if step_ms == 5:
        intervals.insert(0, (0, 5))
    context = [(30, 60), (60, 90), (90, 120), (120, 180), (180, 240)]
    if history_ms == 50:
        context = [(30, 40), (40, 50)]
    intervals.extend((near, far) for near, far in context if far <= history_ms)
    legs = np.stack([velocity_span(recording.angles, anchor, near, far, step_ms) for near, far in intervals],
                    axis=2)
    motion = np.empty((len(anchor), 0))
    if use_imu:
        magnitudes = np.column_stack((np.linalg.norm(recording.imu[:, :3], axis=1) - 9.80665,
                                      np.linalg.norm(recording.imu[:, 3:], axis=1)))
        motion = np.column_stack([magnitudes[anchor - lag // step_ms] for lag in (0, 30, 60, 120)])
    continuous = np.isclose(np.diff(t), step_ms, atol=.1, rtol=0)
    valid = np.lib.stride_tricks.sliding_window_view(continuous, stride).all(axis=1)
    x = np.full((len(t), 2, 2 * len(intervals) + motion.shape[1]), np.nan, dtype=np.float32)
    for side in (0, 1):
        current = np.column_stack((legs[:, side], legs[:, 1-side], motion))
        x[anchor[valid], side] = current[valid]
    trial = recording.trial
    return Trial(trial.name, t, x, trial.onset, trial.standing, trial.label_mask)


def rule_scores(recording, step_ms, velocity_min, acceleration_delta, contralateral_floor):
    t = recording.trial.time_ms
    span = 30 // step_ms
    anchor = np.arange(span, len(t))
    recent = velocity_span(recording.angles, anchor, 0, 10, step_ms)
    earlier = velocity_span(recording.angles, anchor, 10, 30, step_ms)
    valid = np.lib.stride_tricks.sliding_window_view(np.isclose(np.diff(t), step_ms, atol=.1, rtol=0), span).all(axis=1)
    crossing = ((recent < -velocity_min) & (earlier >= -velocity_min)
                & (earlier - recent >= acceleration_delta) & (recent[:, ::-1] >= contralateral_floor))
    scores = np.zeros((len(t), 2))
    scores[anchor[valid]] = crossing[valid]
    return recording.trial, scores


def score_key(metrics):
    # Reward on-time events, allow small prediction lead, penalize duplicates and quiet triggers.
    useful = metrics["on_time_0_to_30_ms"] + .3 * metrics["early_matches"]
    cost = metrics["reference_onsets"] + metrics["triggers"] + metrics["standing_triggers"]
    return 2 * useful / max(1, cost)


def meets_precision(metrics):
    return (metrics["triggers"] >= MIN_TRIGGERS
            and metrics["unmatched_pct"] is not None and metrics["unmatched_pct"] < TARGET_UNMATCHED_PCT)


def rank(metrics):
    return meets_precision(metrics), score_key(metrics)


def thresholds(scored):
    for holdoff in HOLDOFF_MS:
        for threshold in THRESHOLDS:
            yield float(threshold), holdoff, evaluate(scored, threshold, holdoff)


def recall_evaluation(scored, threshold, holdoff):
    count = hit = 0
    for trial, scores in scored:
        left, right = trial.onset
        times = np.sort(np.r_[left, right])
        first = times[np.r_[False, np.diff(times) >= REFERENCE_GAP_MS]] if len(times) else times
        for reference, emitted in zip(trial.onset, triggers(trial, scores, threshold, holdoff)):
            for t in reference[np.isin(reference, first)]:
                count += 1
                hit += bool(np.any((emitted >= t - .01) & (emitted <= t + 30.01)))
    return {"first_after_1500ms_gap": count, "on_time": hit}


def metrics_with_first_steps(scored, threshold, holdoff, recordings=()):
    metrics = evaluate(scored, threshold, holdoff)
    metrics["after_long_gap"] = recall_evaluation(scored, threshold, holdoff)
    if recordings:
        quiet_seconds = quiet_triggers = 0
        for recording, (trial, scores) in zip(recordings, scored):
            quiet_seconds += recording.stationary.sum() * .01
            quiet_times = trial.time_ms[recording.stationary]
            quiet_triggers += sum(np.isin(side, quiet_times).sum()
                                  for side in triggers(trial, scores, threshold, holdoff))
        metrics.update(encoder_quiet_seconds=round(quiet_seconds, 2), encoder_quiet_triggers=int(quiet_triggers))
    return metrics


def fit(training, validation, width, epochs, mine):
    x, y = labeled_rows(training)
    mean, std = x.mean(axis=0), np.maximum(x.std(axis=0), 1e-4)
    normalized = (x - mean) / std
    rng = np.random.default_rng(42)
    weights = [rng.normal(0, np.sqrt(2 / x.shape[1]), (x.shape[1], width)).astype(np.float32),
               np.zeros(width, np.float32), rng.normal(0, np.sqrt(1 / width), width).astype(np.float32),
               np.zeros((), np.float32)]
    negative = np.flatnonzero(y == 0)
    target = max(1, len(negative) // 12)
    best = None
    hard = None
    for epoch in range(1, epochs + 1):
        if mine and epoch >= 7 and epoch % 3 == 1:
            scores = inference(x[negative], mean, std, weights)
            hard = negative[np.argpartition(scores, -target)[-target:]]
        batch_train(normalized, y, weights, rng, hard)
        if epoch % 6 == 0 or epoch == epochs:
            dev = [(trial, inference(trial.x, mean, std, weights)) for trial in validation]
            threshold, holdoff, metrics = max(thresholds(dev), key=lambda pair: rank(pair[2]))
            if best is None or rank(metrics) > rank(best[2]):
                best = threshold, holdoff, metrics, [w.copy() for w in weights]
    threshold, holdoff, metrics, weights = best
    return (threshold, holdoff, metrics), (mean, std, weights)


def experiment(rate, sets, s2, output, epochs):
    step_ms = 1000 // rate
    results = []
    predictions = {}

    def collect(name, setup, dev_metrics, threshold, holdoff, test_scores, s2_scores):
        row = {"name": name, "settings": setup, "threshold": threshold, "holdoff_ms": holdoff,
               "development": dev_metrics, "public_test": metrics_with_first_steps(test_scores, threshold, holdoff)}
        if s2_scores:
            row["s2"] = {r.trial.name: metrics_with_first_steps([p], threshold, holdoff, [r])
                         for r, p in zip(s2, s2_scores)}
            predictions[name] = (s2_scores, threshold, holdoff)
        results.append(row)
        print(f"{rate} Hz {name}: dev {dev_metrics['unmatched_pct']}% unmatched, "
              f"{dev_metrics['timely_recall_pct']}% on time", flush=True)

    chosen_rule = None
    for speed in (.08, .14, .20, .30, .45):
        for delta in (.03, .08, .16):
            for support in (-np.inf, -.1, .1):
                features = [rule_scores(r, step_ms, speed, delta, support) for r in sets["development"]]
                for holdoff in HOLDOFF_MS:
                    report = evaluate(features, .5, holdoff)
                    if chosen_rule is None or rank(report) > rank(chosen_rule[0]):
                        chosen_rule = report, holdoff, (speed, delta, support)
    report, holdoff, params = chosen_rule
    collect("velocity_rule_30ms", {"minimum_flexion_rad_s": params[0], "speed_change_rad_s": params[1],
                                  "opposite_speed_floor": params[2] if np.isfinite(params[2]) else None},
            report, .5, holdoff,
            [rule_scores(r, step_ms, *params) for r in sets["test"]],
            [rule_scores(r, step_ms, *params) for r in s2])

    for context, use_imu in CONTEXTS:
        transformed = {key: [build_features(r, step_ms, context, use_imu) for r in source]
                       for key, source in (*sets.items(), ("s2", s2))}
        for mine in ((False, True) if context == 30 or (context == 240 and not use_imu) else (True,)):
            name = f"mlp_{context}ms_{'imu' if use_imu else 'encoder'}{'_hard_negatives' if mine else ''}"
            (threshold, holdoff, dev), (mean, std, weights) = fit(
                transformed["train"], transformed["development"], 32, epochs, mine)
            test_scores = [(t, inference(t.x, mean, std, weights)) for t in transformed["test"]]
            s2_scores = [(t, inference(t.x, mean, std, weights)) for t in transformed["s2"]]
            collect(name, {"history_ms": context, "imu": use_imu, "hard_negatives": mine}, dev,
                    threshold, holdoff, test_scores, s2_scores)
            np.savez(output / f"{rate}hz_{name}.npz", rate=rate, history_ms=context, use_imu=use_imu,
                     threshold=threshold, holdoff_ms=holdoff, mean=mean, std=std,
                     **{f"p{i}": w for i, w in enumerate(weights)})
    winner = max(results, key=lambda row: rank(row["development"]))
    if s2:
        scored, threshold, holdoff = predictions[winner["name"]]
        for trial, scores in scored:
            with (output / f"s2_{trial.name}.csv").open("w", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("time_ms", "left_score", "right_score", "left_reference", "right_reference",
                                 "left_trigger", "right_trigger"))
                events = triggers(trial, scores, threshold, holdoff)
                labels = (np.isin(trial.time_ms, ts) for ts in (*trial.onset, *events))
                writer.writerows(zip(trial.time_ms.astype(int), *scores.T, *labels))
    return {"selected_on_development": winner["name"], "candidates": results}


def slice_recording(recording, start, stop, suffix):
    trial = recording.trial
    t = trial.time_ms[start:stop]
    # Keep the reference's offline continuation check away from split boundaries.
    onsets = tuple(s[(s >= t[0] + 30) & (s <= t[-1] - 120)] for s in trial.onset)
    section = slice(start, stop)
    label_mask = trial.label_mask[section] if trial.label_mask is not None else None
    return Recording(Trial(f"{trial.name}:{suffix}", t, None, onsets, trial.standing, label_mask),
                     recording.angles[section], recording.imu[section], recording.stationary[section],
                     recording.feedback_speed[section])


def feedback_rule(recording, rpm, confirmation, opposite_floor):
    hit = ((recording.feedback_speed < -rpm)
           & (recording.feedback_speed[:, ::-1] >= opposite_floor))
    confirmed = np.lib.stride_tricks.sliding_window_view(hit, confirmation, axis=0).all(axis=2)
    t = recording.trial.time_ms
    valid = np.isclose(np.diff(t), 10, atol=.1, rtol=0)
    if confirmation > 1:
        contiguous = np.lib.stride_tricks.sliding_window_view(valid, confirmation - 1).all(axis=1)
        confirmed &= contiguous[:, None]
    scores = np.zeros_like(recording.feedback_speed)
    scores[confirmation-1:] = confirmed
    return recording.trial, scores


def scale_features(trial, scale):
    return Trial(trial.name, trial.time_ms, trial.x * scale, trial.onset, trial.standing, trial.label_mask)


def local_experiment(s2, public_train, output, epochs):
    primary, *external = s2
    n = len(primary.trial.time_ms)
    a, b = int(n * .45), int(n * .72)
    train = slice_recording(primary, 0, a, "train")
    dev = slice_recording(primary, a, b, "development")
    test = slice_recording(primary, b, n, "same_recording_test")
    checks = [test, *external]
    rows = []

    def collect(name, options, threshold, holdoff, development, scored):
        tests = {r.trial.name: metrics_with_first_steps([p], threshold, holdoff, [r])
                 for r, p in zip(checks, scored)}
        rows.append({"name": name, "settings": options, "threshold": threshold, "holdoff_ms": holdoff,
                     "development": development, "tests": tests})
        print(f"S2 {name}: dev {development['unmatched_pct']}% unmatched, "
              f"{development['timely_recall_pct']}% on time", flush=True)

    variants = []
    for rpm in (.6, 1.0, 1.4, 1.8, 2.2, 3.0, 4.0, 5.0):
        for confirmation in (1, 2, 3):
            for floor in (-np.inf, -1.0, .5, 2.0):
                params = (rpm, confirmation, floor)
                scored = [feedback_rule(dev, *params)]
                for holdoff in HOLDOFF_MS:
                    variants.append((evaluate(scored, .5, holdoff), holdoff, params))
    metrics, holdoff, params = max(variants, key=lambda entry: rank(entry[0]))
    collect("feedback_velocity_rule", {"rpm": params[0], "consecutive_feedback_rows": params[1],
                                       "opposite_speed_floor_rpm": params[2] if np.isfinite(params[2]) else None},
            .5, holdoff, metrics, [feedback_rule(r, *params) for r in checks])

    for context, mixed, augment in ((30, False, False), (120, False, False), (240, False, False),
                                    (240, True, False), (120, False, True), (240, False, True)):
        name = f"{'mixed' if mixed else 's2'}_mlp_{context}ms" + ("_speed_augmented" if augment else "")
        x = build_features(train, 10, context, False)
        d = build_features(dev, 10, context, False)
        training = [x]
        if mixed:
            # Give the shorter S2 recording more weight alongside the public recordings.
            training = [x] * 3 + [build_features(r, 10, context, False) for r in public_train]
        if augment:
            training.extend(scale_features(x, scale) for scale in (.55, .75, 1.25))
        (threshold, holdoff, metrics), (mean, std, weights) = fit(training, [d], 32, epochs, True)
        transformed = [build_features(r, 10, context, False) for r in checks]
        scores = [(t, inference(t.x, mean, std, weights)) for t in transformed]
        collect(name, {"history_ms": context, "mixed_training": mixed, "speed_augmented": augment},
                threshold, holdoff, metrics, scores)
        np.savez(output / f"100hz_{name}.npz", rate=100, history_ms=context, use_imu=False,
                 threshold=threshold, holdoff_ms=holdoff, mean=mean, std=std,
                 **{f"p{i}": w for i, w in enumerate(weights)})
    winner = max(rows, key=lambda row: rank(row["development"]))
    return {"selected_on_development": winner["name"], "candidates": rows,
            "training_reference_events": sum(map(len, train.trial.onset)),
            "development_start_ms": int(dev.trial.time_ms[0]), "test_start_ms": int(test.trial.time_ms[0])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path(".tmp/gait_public/subset"))
    parser.add_argument("--out", type=Path, default=Path(".tmp/gait_onset/deploy_study"))
    parser.add_argument("--s2", type=Path, nargs="+", required=True)
    parser.add_argument("--epochs", type=int, default=18)
    parser.add_argument("--local-only", action="store_true", help="run only the S2 adaptation comparison")
    args = parser.parse_args()
    if args.epochs < 1:
        parser.error("--epochs must be positive")
    args.out.mkdir(parents=True, exist_ok=True)
    s2 = [load_s2(path) for path in args.s2]
    result = {"min_triggers_for_precision_target": MIN_TRIGGERS, "unmatched_target_pct": TARGET_UNMATCHED_PCT,
              "public_split": SPLITS, "s2_reference": "offline joint-speed proxy", "rates": {}}
    if args.local_only:
        public_train = load_public(args.data, SPLITS["train"], 10)
    else:
        for rate in (200, 100):
            sets = {name: load_public(args.data, subjects, 1000 // rate) for name, subjects in SPLITS.items()}
            result["rates"][str(rate)] = experiment(rate, sets, s2 if rate == 100 else [], args.out, args.epochs)
        (args.out / "report.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        public_train = sets["train"]
    local = local_experiment(s2, public_train, args.out, args.epochs)
    (args.out / "local_report.json").write_text(json.dumps(local, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
