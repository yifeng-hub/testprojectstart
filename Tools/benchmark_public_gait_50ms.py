"""Benchmark public gait event models with a configurable detection deadline."""

import argparse
import json
from pathlib import Path

from compare_gait_onset import build_features
from train_gait_onset import batch_train, evaluate, inference, labeled_rows
from train_public_gait_events import PERIOD_MS, load_public_only
from train_gait_phase import np

TARGET_RECALL_PCT = 90
TARGET_UNMATCHED_PCT = 5
MIN_DEV_TRIGGERS = 20
HOLD_MS = (0, 160, 260, 360, 450)
CUTS = np.r_[np.linspace(.1, .94, 43), [.95, .96, .97, .98, .99, .995, .998, .9995]]
POLICIES = (("none", 1), ("flexion", 1), ("bilateral_motion", 1), ("paired_extension", 1),
            ("none", 2), ("bilateral_motion", 2), ("paired_extension", 2), ("none", 3))
MODELS_50MS = (
    (50, False, 32, 35),
    (120, False, 32, 35),
    (240, False, 32, 35),
    (240, False, 64, 35),
    (240, False, 32, 45),
    (240, True, 32, 35),
)
MODELS_100MS = (
    (120, False, 32, 65),
    (240, False, 32, 65),
    (240, False, 64, 65),
    (240, False, 32, 85),
    (240, True, 32, 65),
    (240, True, 32, 85),
)


def qualifies(metrics):
    false_count = metrics["unmatched_triggers"]
    triggers = metrics["triggers"]
    return (triggers >= MIN_DEV_TRIGGERS
            and false_count * 100 <= TARGET_UNMATCHED_PCT * triggers)


def meets_target(metrics):
    return qualifies(metrics) and metrics["timely_recall_pct"] >= TARGET_RECALL_PCT


def balanced_rank(metrics):
    useful = metrics["on_time_matches"]
    denominator = metrics["reference_onsets"] + metrics["triggers"] + metrics["standing_triggers"]
    return meets_target(metrics), 2 * useful / max(1, denominator)


def scored_trials(trials, params, guard="none", confirm_rows=1):
    mean, std, weights = params
    scores = [(trial, inference(trial.x, mean, std, weights)) for trial in trials]
    if guard == "none" and confirm_rows == 1:
        return scores
    result = []
    for trial, prediction in scores:
        # At 200 Hz, feature 2 is the trailing 20 ms velocity of this hip.
        velocity = trial.x[:, :, 2]
        if guard != "none":
            allowed = velocity <= -.10
            if guard == "bilateral_motion":
                allowed &= np.maximum(abs(velocity), abs(velocity[:, ::-1])) >= .28
            if guard == "paired_extension":
                allowed &= velocity[:, ::-1] >= .05
            prediction = np.where(allowed, prediction, np.nan)
        if confirm_rows > 1:
            windows = np.lib.stride_tricks.sliding_window_view(prediction, confirm_rows, axis=0)
            confirmed = np.full_like(prediction, np.nan)
            confirmed[confirm_rows - 1:] = windows.min(axis=2)
            prediction = confirmed
        result.append((trial, prediction))
    return result


def operating_points(scored, deadline_ms, holdoffs=HOLD_MS, cuts=CUTS):
    for holdoff in holdoffs:
        for threshold in cuts:
            yield float(threshold), holdoff, evaluate(scored, threshold, holdoff, deadline_ms)


def fit(training, development, width, positive_ms, epochs, deadline_ms):
    x, y = labeled_rows(training, positive_ms)
    rng = np.random.default_rng(42)
    mean, std = x.mean(axis=0), np.maximum(x.std(axis=0), 1e-4)
    normalized = (x - mean) / std
    weights = [rng.normal(0, np.sqrt(2 / x.shape[1]), (x.shape[1], width)).astype(np.float32),
               np.zeros(width, np.float32), rng.normal(0, np.sqrt(1 / width), width).astype(np.float32),
               np.zeros((), np.float32)]
    negative = np.flatnonzero(y == 0)
    hard_count = max(1, len(negative) // 12)
    hard = None
    best = None
    for epoch in range(1, epochs + 1):
        if epoch >= 7 and epoch % 3 == 1:
            predicted = inference(x[negative], mean, std, weights)
            hard = negative[np.argpartition(predicted, -hard_count)[-hard_count:]]
        batch_train(normalized, y, weights, rng, hard)
        if epoch % 6 == 0 or epoch == epochs:
            dev = scored_trials(development, (mean, std, weights))
            points = operating_points(dev, deadline_ms, (160, 260, 450), CUTS[::2])
            _, _, metrics = max(points, key=lambda row: balanced_rank(row[2]))
            key = balanced_rank(metrics)
            if best is None or key > best[0]:
                best = key, [w.copy() for w in weights], epoch
    return (mean, std, best[1]), best[2]


def calibration(trials, params, deadline_ms):
    for guard, confirm_rows in POLICIES:
        dev = scored_trials(trials, params, guard, confirm_rows)
        for threshold, holdoff, metrics in operating_points(dev, deadline_ms):
            yield {"guard": guard, "confirm_rows": confirm_rows, "threshold": threshold,
                   "holdoff_ms": holdoff, "metrics": metrics}


def rank_precision(point):
    m = point["metrics"]
    return (m["on_time_matches"], -m["unmatched_pct"], m["triggers"])


def validation(trials, params, point, deadline_ms):
    scored = scored_trials(trials, params, point["guard"], point.get("confirm_rows", 1))
    return evaluate(scored, point["threshold"], point["holdoff_ms"], deadline_ms)


def load_weights(path):
    with np.load(path) as z:
        params = z["mean"], z["std"], [z[f"p{i}"] for i in range(4)]
        point = {"guard": "none", "threshold": float(z["threshold"]), "holdoff_ms": int(z["holdoff_ms"])}
    return params, point


def trained_params(path):
    with np.load(path) as saved:
        params = saved["mean"], saved["std"], [saved[f"p{i}"] for i in range(4)]
        epoch = int(saved["epoch"]) if "epoch" in saved else None
    return params, epoch


def model_name(history, imu, width, positive):
    return f"{history}ms_{'encoder_imu' if imu else 'encoder'}_w{width}_pos{positive}"


def diagnose(candidates):
    enough = [p for p in candidates if p["metrics"]["triggers"] >= MIN_DEV_TRIGGERS]
    precision = [p for p in enough if qualifies(p["metrics"])]
    recall = [p for p in enough if p["metrics"]["timely_recall_pct"] >= TARGET_RECALL_PCT]
    return {"operating_points": len(candidates), "qualified_precision": len(precision),
            "qualified_recall": len(recall), "met_both": sum(meets_target(p["metrics"]) for p in enough),
            "highest_recall_with_5pct_error": max((p["metrics"]["timely_recall_pct"] for p in precision), default=None),
            "lowest_error_with_90pct_recall": min((p["metrics"]["unmatched_pct"] for p in recall), default=None)}


def benchmark(task, recordings, args):
    deadline = args.deadline
    cached_trials = {}

    def load(history, imu):
        key = history, imu
        if key not in cached_trials:
            cached_trials[key] = {split: [build_features(r, PERIOD_MS, history, imu) for r in tasks[task]]
                                  for split, tasks in recordings.items()}
        return cached_trials[key]

    params, old_point = load_weights(args.old / f"{task}_240ms_encoder.npz")
    old_trials = load(240, False)
    old_results = {split: validation(samples, params, old_point, deadline) for split, samples in old_trials.items()
                   if split != "train"}
    fitted = {}
    points = []

    def add_points(name, history, imu, model, origin):
        trials = load(history, imu)
        options = list(calibration(trials["development"], model, deadline))
        fitted[name] = (model, trials, origin)
        for p in options:
            points.append({**p, "model": name})
        best = max(options, key=lambda p: balanced_rank(p["metrics"]))
        m = best["metrics"]
        print(f"{task} {name}: development recall={m['timely_recall_pct']}%, "
              f"unmatched={m['unmatched_pct']}%", flush=True)

    add_points("old_240ms_recalibrated", 240, False, params, {"source": "fixed previous weights"})
    previous_fixed = None
    if deadline == 100:
        latest_report = args.weights_50ms / f"{task}_report.json"
        point = json.loads(latest_report.read_text(encoding="utf-8"))["selected"]["balanced"]
        for history, imu, width, positive in MODELS_50MS:
            name = model_name(history, imu, width, positive)
            model, epoch = trained_params(args.weights_50ms / f"{task}_{name}.npz")
            add_points(name, history, imu, model, {"source": "50 ms weights", "epoch": epoch})
        previous_model, previous_trials, _ = fitted[point["model"]]
        previous_fixed = {split: validation(samples, previous_model, point, deadline)
                          for split, samples in previous_trials.items() if "test" in split}

    configs = MODELS_100MS if deadline == 100 else MODELS_50MS
    for history, imu, width, positive in configs:
        name = model_name(history, imu, width, positive)
        trials = load(history, imu)
        path = args.out / f"{task}_{name}.npz"
        if args.reuse_trained:
            model, epoch = trained_params(path)
        else:
            model, epoch = fit(trials["train"], trials["development"], width, positive, args.epochs, deadline)
            mean, std, weights = model
            np.savez(path, rate=200, history_ms=history, use_imu=imu, epoch=epoch, mean=mean, std=std,
                     **{f"p{i}": w for i, w in enumerate(weights)})
        origin = {"history_ms": history, "uses_imu": imu, "width": width, "positive_ms": positive, "epoch": epoch}
        add_points(name, history, imu, model, origin)

    balanced = max(points, key=lambda p: balanced_rank(p["metrics"]))
    precision = max((p for p in points if qualifies(p["metrics"])), key=rank_precision, default=None)
    highest_recall = max((p for p in points if p["metrics"]["triggers"] >= MIN_DEV_TRIGGERS),
                         key=lambda p: (p["metrics"]["on_time_matches"], -p["metrics"]["unmatched_pct"]))
    selected = {}
    for name, point in (("balanced", balanced), ("precision_first", precision), ("max_recall", highest_recall)):
        if point is None:
            selected[name] = None
            continue
        model, trials, origin = fitted[point["model"]]
        selected[name] = {**point, "origin": origin,
                          "test": {k: validation(v, model, point, deadline) for k, v in trials.items() if "test" in k}}
    counts = {name: diagnose([p for p in points if p["model"] == name]) for name in fitted}
    return {"baseline_original_weights": old_results, "fixed_50ms_policy": previous_fixed,
            "development_search": diagnose(points), "selected": selected, "model_search": counts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path(".tmp/gait_public/subset"))
    parser.add_argument("--old", type=Path, default=Path(".tmp/gait_onset/public_relabel"))
    parser.add_argument("--out", type=Path)
    parser.add_argument("--deadline", type=int, choices=(50, 100), default=50)
    parser.add_argument("--weights-50ms", type=Path, default=Path(".tmp/gait_onset/public_50ms"))
    parser.add_argument("--epochs", type=int, default=12)
    parser.add_argument("--task", choices=("hip_onset", "toe_off"))
    parser.add_argument("--reuse-trained", action="store_true", help="reuse candidate weights and recalibrate")
    args = parser.parse_args()
    if args.epochs < 1:
        parser.error("--epochs must be positive")
    if args.out is None:
        args.out = Path(f".tmp/gait_onset/public_{args.deadline}ms")
    args.out.mkdir(parents=True, exist_ok=True)
    recordings, _, cohort = load_public_only(args.data)
    report = {"deadline_ms": args.deadline, "required_recall_pct": TARGET_RECALL_PCT,
              "max_unmatched_pct": TARGET_UNMATCHED_PCT, "cohorts": cohort, "models": {}}
    for task in (args.task,) if args.task else ("hip_onset", "toe_off"):
        results = benchmark(task, recordings, args)
        report["models"][task] = results
        (args.out / f"{task}_report.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n",
                                                      encoding="utf-8")
    filename = f"{args.task}_run.json" if args.task else "report.json"
    (args.out / filename).write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
