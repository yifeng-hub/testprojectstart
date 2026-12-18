"""Run a saved gait-phase model offline on an S2 observations.csv file."""
import argparse
import csv
from pathlib import Path

from train_gait_phase import LAGS, PHASES, TAU, features, forward, np, read_columns

COLUMNS = (
    "time_ms", "left_joint_deg", "right_joint_deg", "left_joint_rpm", "right_joint_rpm",
    "accel_x_mg", "accel_y_mg", "accel_z_mg", "gyro_x_mdps", "gyro_y_mdps", "gyro_z_mdps",
)
FIELDS = ("time_ms", "valid", "walk_probability", "left_heel_phase", "right_heel_phase",
          "left_toe_phase", "right_toe_phase")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("observations", type=Path)
    parser.add_argument("--model", type=Path, default=Path(".tmp/gait_model/gait_phase.npz"))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    observations = read_columns(args.observations, COLUMNS)
    if len(observations) <= LAGS[-1]:
        parser.error("Need more than 24 observations for the causal window.")
    raw = observations[:, 1:]
    raw *= np.array([np.pi / 180] * 2 + [TAU / 60] * 2 + [9.80665 / 1000] * 3 + [np.pi / 180000] * 3)
    x = features(raw).astype(np.float32)
    good_time = np.diff(observations[:, 0]) == 10
    valid = np.isfinite(x).all(axis=1) & np.lib.stride_tricks.sliding_window_view(good_time, LAGS[-1]).all(axis=1)
    with np.load(args.model) as model:
        if not np.array_equal(model["lags"], LAGS) or not np.array_equal(model["phases"], PHASES):
            raise ValueError("Model feature layout is incompatible")
        weights = [model[f"p{i}"] for i in range(6)]
        pred = forward((x[valid] - model["mean"]) / model["std"], weights)[2]
    count = len(PHASES)
    phase = (np.arctan2(pred[:, count:2 * count], pred[:, :count]) / TAU) % 1
    prob = 1 / (1 + np.exp(-np.clip(pred[:, -1], -30, 30)))
    predictions = iter(zip(prob, phase))
    with args.out.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        for i, row in enumerate(observations):
            ready = i >= LAGS[-1] and bool(valid[i - LAGS[-1]])
            values = ()
            if ready:
                likelihood, phases = next(predictions)
                values = (float(likelihood), *(float(value) if likelihood >= 0.5 else None for value in phases))
            writer.writerow((int(row[0]), int(ready), *values, *([None] * (5 - len(values)))))
    print(f"{int(valid.sum())}/{len(observations)} valid windows; {(prob >= 0.5).sum()} classified as walking")


if __name__ == "__main__":
    main()
