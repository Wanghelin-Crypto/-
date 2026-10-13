"""Summarize enabled/disabled intervals in EmberProbe chassis CSV exports."""
import csv
import argparse
import json
import statistics
from datetime import datetime
from pathlib import Path


def load(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        raw = list(csv.DictReader(stream))
    rows = []
    for item in raw:
        row = {key.split(" [")[0]: float(value) for key, value in item.items() if key != "time"}
        row["time"] = datetime.fromisoformat(item["time"])
        rows.append(row)
    return rows


def stat(values):
    return dict(n=len(values), min=min(values), max=max(values), mean=statistics.mean(values), sd=statistics.pstdev(values))


def report(path):
    rows = load(path)
    intervals = []
    for row in rows:
        state = (row["chassis_move.start_flag"], row["chassis_control_mode"])
        if not intervals or state != intervals[-1][0]:
            intervals.append((state, []))
        intervals[-1][1].append(row)
    print("FILE", path, "ROWS", len(rows))
    for state, samples in intervals:
        print("INTERVAL", state, samples[0]["time"].isoformat(), samples[-1]["time"].isoformat(), len(samples))
    keys = ["chassis_move.v_set", "chassis_move.v_filter", "chassis_move.v_filter_test", "chassis_move.x_filter",
            "chassis_move.wheel_motor[0].wheel_T", "chassis_move.wheel_motor[1].wheel_T",
            "chassis_move.myPithR", "chassis_move.myPithGyroR", "right.FN", "left.FN"]
    for state, samples in intervals:
        if len(samples) < 10:
            continue
        # Exclude the first five seconds of each enabled interval (self-righting).
        steady = [r for r in samples if (r["time"] - samples[0]["time"]).total_seconds() >= 5] if state[0] else samples
        if not steady:
            continue
        print("STATS", state, steady[0]["time"].isoformat(), "n", len(steady))
        for key in keys:
            print(key, json.dumps(stat([r[key] for r in steady])))
        print("filtered_minus_raw", json.dumps(stat([r["chassis_move.v_filter"] - r["chassis_move.v_filter_test"] for r in steady])))
        last = steady[-1]["time"]
        tail = [r for r in steady if (last-r["time"]).total_seconds() <= 10]
        print("LAST10S", {key: round(stat([r[key] for r in tail])["mean"], 6) for key in keys})
        print("force_gate_count", sum(r["chassis_move.right_liftoff_flag"] or r["chassis_move.left_liftoff_flag"] for r in steady))
        print("torque_gap_count", {key: sum(.3 < abs(r[key]) < .6 for r in steady) for key in keys[4:6]})
        resets = [(r["time"].isoformat(), prev["chassis_move.x_filter"], r["chassis_move.x_filter"])
                  for prev, r in zip(steady, steady[1:])
                  if abs(prev["chassis_move.x_filter"]) > .01 and abs(r["chassis_move.x_filter"]) < 1e-7]
        print("position_resets", resets)


def plot(paths, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    selected = []
    for path in paths:
        rows = load(path)
        intervals = []
        active = False
        for row in rows:
            if row["chassis_move.start_flag"] == 1 and row["chassis_control_mode"] == 3:
                if not active:
                    intervals.append([])
                intervals[-1].append(row)
                active = True
            else:
                active = False
        if not intervals:
            continue
        last = intervals[-1]
        last = [r for r in last if (r["time"]-last[0]["time"]).total_seconds() >= 5]
        selected.append((Path(path).stem, last))
    fig, axes = plt.subplots(3, len(selected), figsize=(12, 8), squeeze=False, constrained_layout=True)
    for col, (name, rows) in enumerate(selected):
        t = [(r["time"]-rows[0]["time"]).total_seconds() for r in rows]
        def series(values):
            x, y = [], []
            for i, value in enumerate(values):
                if i and t[i]-t[i-1] > 1:
                    x.append(t[i])
                    y.append(float("nan"))
                x.append(t[i])
                y.append(value)
            return x, y
        raw = [r["chassis_move.v_filter_test"] for r in rows]
        fused = [r["chassis_move.v_filter"] for r in rows]
        axes[0, col].plot(*series(raw), label="Wheel/leg velocity", lw=1)
        axes[0, col].plot(*series(fused), label="Fused feedback (recorded)", lw=1)
        bias = statistics.mean(f-r for f, r in zip(fused, raw))
        axes[0, col].set_title(f"{name}\nMean fused - wheel = {bias:+.4f} m/s", fontsize=10)
        axes[1, col].plot(*series([r["chassis_move.x_filter"] for r in rows]), color="tab:purple")
        axes[2, col].plot(*series([r["chassis_move.wheel_motor[0].wheel_T"] for r in rows]), label="Right stored command", lw=1)
        axes[2, col].plot(*series([r["chassis_move.wheel_motor[1].wheel_T"] for r in rows]), label="Left stored command", lw=1)
        axes[2, col].set_xlabel("Seconds from selected standing segment")
        for ax in axes[:, col]:
            ax.grid(alpha=.25)
            ax.axhline(0, color="black", lw=.5)
    for row, label in enumerate(("Velocity (m/s)", "Hold displacement (m)", "Wheel command (N m)")):
        axes[row, 0].set_ylabel(label)
    axes[0, 0].legend(fontsize=8)
    axes[2, 0].legend(fontsize=8)
    fig.suptitle("Measured standing data before this correction; v_set = 0\nSeparate live reads are not atomic; wheel signs are mirrored")
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+")
    parser.add_argument("--plot", type=Path)
    args = parser.parse_args()
    for path in args.paths:
        report(path)
    if args.plot:
        plot(args.paths, args.plot)
