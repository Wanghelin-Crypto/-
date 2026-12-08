from __future__ import annotations

import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[3]
SOURCE = ROOT / "emberprobe-live-20261014-004021.csv"
OUT = Path(__file__).resolve().parent

df = pd.read_csv(SOURCE)
df["t"] = pd.to_datetime(df["time"], utc=True)
df["elapsed_s"] = (df["t"] - df["t"].iloc[0]).dt.total_seconds()
df["gap_s"] = df["elapsed_s"].diff()
enabled = df["chassis_move.start_flag [u8]"] == 1
v = df["chassis_move.v_filter [f32]"]
u = df["chassis_move.speed_pid_output [f32]"]
x = v[enabled].to_numpy()
y = u[enabled].to_numpy()
slope, intercept = np.polyfit(x, y, 1)
prediction = slope * x + intercept
correlation = np.corrcoef(x, y)[0, 1]

# Break plotted lines at long gaps so sparse data does not look continuous.
series = df.copy()
long_gap = series["gap_s"] > 1.0
for column in ("chassis_move.v_filter [f32]", "chassis_move.speed_pid_output [f32]"):
    series.loc[long_gap, column] = np.nan

fig, axes = plt.subplots(3, 1, figsize=(12, 9), constrained_layout=True)
axes[0].plot(series["elapsed_s"], series["chassis_move.v_set [f32]"], label="v_set (command)", color="#444444")
axes[0].plot(series["elapsed_s"], series["chassis_move.v_filter [f32]"], marker=".", ms=3, label="v_filter (feedback)", color="#1479b8")
axes[0].axhline(0, color="black", lw=0.7)
axes[0].set_ylabel("m/s")
axes[0].set_title("Saved history: zero speed target and measured velocity")
axes[0].legend(loc="upper right")

axes[1].plot(series["elapsed_s"], series["chassis_move.speed_pid_output [f32]"], marker=".", ms=3, color="#db7917")
axes[1].axhline(0, color="black", lw=0.7)
axes[1].set_ylabel("speed PID output")
axes[1].set_title("Velocity-loop response")

axes[2].scatter(x, y, s=15, alpha=0.7, color="#6a52a3", label="enabled samples")
fit_x = np.linspace(float(np.min(x)), float(np.max(x)), 100)
axes[2].plot(fit_x, slope * fit_x + intercept, color="#d13a3a",
             label=f"fit: y={slope:.3f}x {intercept:+.4f}; r={correlation:.4f}")
axes[2].set_xlabel("v_filter (m/s)")
axes[2].set_ylabel("speed_pid_output")
axes[2].set_title("Saved enabled samples: PID output vs measured velocity")
axes[2].legend(loc="upper right")

for axis in axes[:2]:
    axis.set_xlabel("seconds from first saved sample")
    axis.grid(alpha=0.25)
axes[2].grid(alpha=0.25)
fig.suptitle("Offline check only — no motion-command release event in this capture", fontsize=13)
plot_path = OUT / "zero_target_saved_history.png"
fig.savefig(plot_path, dpi=160)
plt.close(fig)

report = {
    "source": SOURCE.name,
    "rows": int(len(df)),
    "time_utc": [df["t"].iloc[0].isoformat(), df["t"].iloc[-1].isoformat()],
    "enabled_rows": int(enabled.sum()),
    "v_set_all_zero": bool((df["chassis_move.v_set [f32]"] == 0).all()),
    "v_filter_enabled_range_mps": [float(v[enabled].min()), float(v[enabled].max())],
    "speed_pid_enabled_range": [float(u[enabled].min()), float(u[enabled].max())],
    "speed_pid_linear_fit_vs_v_filter": {
        "slope": float(slope),
        "intercept": float(intercept),
        "correlation": float(correlation),
        "rmse": float(np.sqrt(np.mean((y - prediction) ** 2))),
    },
    "largest_sample_gap_s": float(df["gap_s"].max()),
    "gaps_over_1s": int((df["gap_s"] > 1).sum()),
    "limitations": [
        "v_set is zero throughout; there is no forward/reverse release edge.",
        "The capture has no x_filter, chassis_motion_active, left wheel speed, or actual motor current.",
        "Several acquisition gaps exceed one second; this is not a continuous stop transient.",
    ],
}
(OUT / "zero_target_saved_history.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
print(json.dumps(report, indent=2))
print(f"plot={plot_path}")
