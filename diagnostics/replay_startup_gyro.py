"""Approximate filter replay of 3 ms data. This is not a closed-loop simulation."""
import json
import re
from pathlib import Path

import numpy as np

from analyze_startup_capture import load, stats

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT/'diagnostics/standing_20261014'


def gain(q, r=.1):
    p = (-q + np.sqrt(q*q+4*q*r))/2
    return (p+q)/(p+q+r)


def filtered(raw, q):
    k = gain(q)
    # Hold each 3 ms observation for three nominal INS updates.
    alpha = 1-(1-k)**3
    x = raw[0]
    out = []
    for v in raw:
        x += alpha*(v-x)
        out.append(x)
    return np.array(out)


def shift(raw, used):
    errors = [(lag, float(np.mean((raw[:-lag or None]-used[lag:])**2))) for lag in range(21)]
    return min(errors, key=lambda x:x[1])[0]*3


def run():
    rows = load(FOLDER)['right']
    assert len(rows)==480
    raw = np.array([r['gyro_raw'] for r in rows])
    used = np.array([r['gyro_used'] for r in rows])
    t = (np.array([r['tick_ms'] for r in rows])-rows[0]['tick_ms'])/1000
    source = (ROOT/'chassis_001/User/APP/chassisR_task.c').read_text(encoding='utf-8-sig')
    block = source.split('float Poly_Coefficient[12][4]={',1)[1].split('};',1)[0]
    coeff = np.array([float(x) for x in re.findall(r'[-+]?\d+\.\d+',block)]).reshape(12,4)
    sides = load(FOLDER)
    length = np.array([(r['length']+l['length'])/2 for r,l in zip(sides['right'],sides['left'])])
    wheel_gain = np.polyval(coeff[5], length)
    hip_gain = np.polyval(coeff[11], length)
    report = {'limitation': '3 ms gyro samples held for three nominal 1 ms updates. Missing intermediate IMU samples; right task gain approximated by paired mean length. Other state trajectories fixed. Torque differences are gyro-term differences only, before saturation and low-support suppression. No prediction of physical rocking reduction.', 'options': {}}
    traces = {}
    for q in (.0001, .001):
        replay = filtered(raw,q)
        traces[q] = replay
        normal = t>=.249
        late = t>=.6
        k = gain(q)
        report['options'][str(q)] = dict(steady_gain=float(k), tau_ms=float(-1/np.log(1-k)),
            best_shift_ms=shift(raw,replay), rms_error_to_raw=float(np.sqrt(np.mean((raw[normal]-replay[normal])**2))),
            delta_wheel_gyro_term_Nm=stats(wheel_gain[normal]*(replay[normal]-used[normal])),
            delta_hip_gyro_term_Nm=stats(hip_gain[normal]*(replay[normal]-used[normal])),
            late_sample_difference_sd_rad_s=float(np.std(np.diff(replay[late]))))
    report['baseline_replay_rms_error_to_recorded'] = float(np.sqrt(np.mean((traces[.0001]-used)**2)))
    report['recorded_best_shift_ms'] = shift(raw,used)
    (FOLDER/'startup_gyro_replay.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2,1,figsize=(12,7),sharex=True,constrained_layout=True)
    axes[0].plot(t,raw,label='Raw gyro',alpha=.65)
    axes[0].plot(t,used,label='Recorded control gyro')
    axes[0].plot(t,traces[.001],label='Approximate q=0.001 replay')
    axes[0].set_ylabel('Pitch rate (rad/s)')
    axes[1].plot(t,wheel_gain*(traces[.001]-used),label='Right wheel gyro-term difference')
    axes[1].plot(t,hip_gain*(traces[.001]-used),label='Right hip gyro-term difference')
    axes[1].set_ylabel('Torque term difference (Nm)')
    axes[1].set_xlabel('Seconds since enable')
    for ax in axes:
        ax.axvline(.249,color='black',ls='--',lw=.8)
        ax.grid(alpha=.2)
        ax.legend()
    fig.savefig(FOLDER/'startup_gyro_replay.png',dpi=140)
    plt.close(fig)
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    run()
