"""Offline LQR gain and per-term torque curves for the epoch-2 startup trace.

Read-only analysis. Saturated wheel requests are flagged, not silently fitted.
"""
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.linalg import solve_continuous_are


ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT / "diagnostics/standing_20261014/gyro_fast_epoch2/lqr_replay_normal"
OUT = ROOT / "diagnostics/standing_20261014/lqr_curve_report"


def load_coefficients():
    source = (ROOT / "chassis_001/User/APP/chassisR_task.c").read_text(encoding="utf-8-sig")
    block = source.split("float Poly_Coefficient[12][4]={", 1)[1].split("};", 1)[0]
    return np.array([float(v) for v in re.findall(r"[-+]?\d+\.\d+", block)]).reshape(12, 4)


def direct_gain(length, mass=16.85):
    radius, wheel_mass, leg_mass, body_offset = 0.0675, 0.566, 1.258, 0.05
    lower = length / 2
    iw = 0.5 * wheel_mass * radius**2
    ip = leg_mass * (length**2 + 0.06**2) / 12
    im = mass * (0.14**2 + 0.35**2) / 12
    coupling = mass * length + leg_mass * lower
    h = np.array([
        [ip + mass * length**2 + leg_mass * lower**2, coupling, -mass * body_offset * length],
        [coupling, mass + leg_mass + wheel_mass + iw / radius**2, -mass * body_offset],
        [-mass * body_offset * length, -mass * body_offset, im + mass * body_offset**2],
    ])
    g = np.diag([9.8 * coupling, 0.0, mass * 9.8 * body_offset])
    u = np.array([[-1.0, 1.0], [1 / radius, 0.0], [0.0, 1.0]])
    a, b = np.zeros((6, 6)), np.zeros((6, 2))
    a[[0, 2, 4], [1, 3, 5]] = 1.0
    a[np.ix_([1, 3, 5], [0, 2, 4])] = np.linalg.solve(h, g)
    b[[1, 3, 5], :] = np.linalg.solve(h, u)
    q = np.diag([17.0, 1.0, 70.0, 1.0, 7000.0, 20.0])
    r = np.diag([45.0, 2.0])
    p = solve_continuous_are(a, b, q, r)
    return np.linalg.solve(r, b.T @ p)


def main():
    OUT.mkdir(exist_ok=True)
    coefficients = load_coefficients()
    data = {}
    for side in ("right", "left"):
        with (FOLDER / f"frozen_{side}.csv").open(encoding="utf-8", newline="") as f:
            data[side] = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]
    ticks_r = [r["tick_ms"] for r in data["right"]]
    assert ticks_r == [r["tick_ms"] for r in data["left"]]

    mean_length = (np.array([r["length"] for r in data["right"]]) +
                   np.array([r["length"] for r in data["left"]])) / 2
    theta_offset = -0.2356 * mean_length + 0.098173
    power = 0.6
    term_names = ["theta", "theta_rate", "position", "speed", "pitch", "gyro", "yaw"]
    terms, saturated = {}, {}
    for side in ("right", "left"):
        rows = data[side]
        gain_length = mean_length if side == "right" else np.array([r["length"] for r in rows])
        gains = np.array([np.polyval(coefficients[i], gain_length) for i in range(12)]).T
        sign = -1.0 if side == "right" else 1.0
        def arr(key):
            return np.array([r[key] for r in rows])
        pitch_state = -arr("pitch_used") if side == "right" else arr("pitch_used")
        gyro_state = -arr("gyro_used") if side == "right" else arr("gyro_used")
        terms[side] = {
            "theta": sign * gains[:, 0] * (arr("theta") + theta_offset),
            "theta_rate": sign * gains[:, 1] * arr("theta_rate"),
            "position": sign * gains[:, 2] * (-arr("position")) * power,
            "speed": sign * gains[:, 3] * arr("speed_pid") * power,
            "pitch": sign * gains[:, 4] * (pitch_state + 0.02),
            "gyro": sign * gains[:, 5] * gyro_state,
            "yaw": -arr("turn_torque"),
        }
        wheel = arr("wheel_final")
        saturated[side] = np.abs(wheel) >= 4.499
        terms[side]["replay"] = sum(terms[side].values())
        terms[side]["observed"] = wheel

    fig, axes = plt.subplots(8, 2, figsize=(13, 18), sharex=True)
    time = np.array([r["time_s"] for r in data["right"]])
    for col, side in enumerate(("right", "left")):
        for row, name in enumerate(term_names + ["replay_vs_observed"]):
            ax = axes[row, col]
            if name == "replay_vs_observed":
                ax.plot(time, terms[side]["observed"], label="observed wheel_final", lw=1.6)
                ax.plot(time, terms[side]["replay"], "--", label="LQR replay (unsaturated terms)", lw=1.2)
                sat = saturated[side]
                if sat.any():
                    ax.scatter(time[sat], terms[side]["observed"][sat], color="red", s=14, zorder=3,
                               label="wheel saturated")
                ax.set_ylabel("N·m")
                ax.legend(fontsize=7)
            else:
                ax.plot(time, terms[side][name], lw=1.2)
                ax.set_ylabel(f"{name}\nN·m")
            ax.grid(alpha=.25)
            if row == 3:
                ax.set_xlabel("time since enable (s)")
        axes[0, col].set_title(f"{side} wheel LQR terms (normal-balance samples)")
    fig.suptitle("Epoch-2 startup: LQR torque decomposition, inferred power=0.6")
    fig.tight_layout()
    fig.savefig(OUT / "lqr_terms_startup.png", dpi=150)
    plt.close(fig)

    lengths = np.linspace(0.10, 0.46, 181)
    firmware = np.array([[np.polyval(coefficients[i], L) for i in range(12)] for L in lengths])
    exact = np.array([direct_gain(L).reshape(12) for L in lengths])
    fig, axes = plt.subplots(3, 4, figsize=(14, 8), sharex=True, constrained_layout=True)
    for i, ax in enumerate(axes.flat):
        ax.plot(lengths, exact[:, i], label="direct LQR model", lw=1.6)
        ax.plot(lengths, firmware[:, i], "--", label="firmware polynomial", lw=1.1)
        ax.set_title(f"K[{i // 6 + 1},{i % 6 + 1}]")
        ax.grid(alpha=.25)
        if i >= 8:
            ax.set_xlabel("mean leg length (m)")
    axes[0, 0].legend(fontsize=8)
    fig.suptitle("LQR gain check: direct solution vs firmware cubic fit (M1=16.85 kg)")
    fig.savefig(OUT / "lqr_gain_fit_check.png", dpi=150)
    plt.close(fig)

    nominal = 0.19
    rel_err = np.linalg.norm(firmware_gain_diff := firmware[np.argmin(abs(lengths - nominal))] -
                             direct_gain(nominal).reshape(12)) / np.linalg.norm(direct_gain(nominal).reshape(12))
    max_rel = max(np.linalg.norm(firmware[i] - exact[i]) / np.linalg.norm(exact[i]) for i in range(len(lengths)))
    poles = [max(np.linalg.eigvals(direct_gain(L).reshape(2, 6) * 0 + 0).real) for L in []]  # placeholder removed
    report = {
        "samples": len(time), "time_span_s": [float(time[0]), float(time[-1])],
        "power_scale_used": power,
        "saturated_samples": {s: int(saturated[s].sum()) for s in saturated},
        "term_stats": {s: {k: {"min": float(np.min(v)), "max": float(np.max(v)),
                               "mean": float(np.mean(v))} for k, v in terms[s].items()
                           if k not in ("replay", "observed")} for s in terms},
        "gain_check": {"nominal_length_m": nominal,
                       "nominal_relative_error": float(rel_err),
                       "max_relative_error_0p10_0p46": float(max_rel)},
        "note": "Replay excludes wheel saturation clipping; saturated frames flagged in plot.",
    }
    (OUT / "lqr_curve_summary.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
