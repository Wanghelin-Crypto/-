"""Validate and summarize frozen firmware trace chunks; never accesses hardware."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

EXPECTED_HASH = 'aed1cb568708060694864813edd152e17dbfe6a67d5e29ddb38528baf40f3324'


def load(folder):
    sides = {'right': {}, 'left': {}}
    for path in sorted(folder.glob('short_chunk_*.json')):
        data = json.loads(path.read_text(encoding='utf-8-sig'))
        assert data['elf']['sha256'] == EXPECTED_HASH, path
        for name, value in data['values'].items():
            side = 'right' if 'right' in name else 'left'
            for element in value['tree']['elements']:
                members = element['members']
                assert len(members) == 35, (path, element['index'])
                row = {member['name']: member['value'] for member in members}
                assert all(isinstance(v, (int, float)) and np.isfinite(v) for v in row.values())
                index = element['index']
                assert row['cycle'] == index + 1, (path, index)
                assert index not in sides[side], (path, index)
                sides[side][index] = row
    return {side: [v[i] for i in sorted(v)] for side, v in sides.items()}


def stats(x):
    return dict(min=float(np.min(x)), max=float(np.max(x)), mean=float(np.mean(x)), sd=float(np.std(x)))


def segments(rows, predicate):
    out = []
    start = None
    for i in range(len(rows) + 1):
        on = i < len(rows) and predicate(rows[i])
        if on and start is None:
            start = i
        if not on and start is not None:
            out.append(dict(first_cycle=rows[start]['cycle'], last_cycle=rows[i-1]['cycle'],
                            start_ms=rows[start]['tick_ms']-rows[0]['tick_ms'], duration_ms=(i-start)*3))
            start = None
    return out


def analyze(folder, partial=False):
    data = load(folder)
    metadata = json.loads((folder/'startup_short_metadata.json').read_text(encoding='utf-8-sig'))
    summary = {'elf_sha256': EXPECTED_HASH, 'complete': all(len(r)==480 for r in data.values()), 'sides': {}}
    if not partial:
        assert summary['complete'], {s:len(r) for s,r in data.items()}
    for side, rows in data.items():
        assert rows
        ticks = np.array([r['tick_ms'] for r in rows])
        assert np.all(np.diff(ticks)==3), (side, np.unique(np.diff(ticks)))
        initial_tick = metadata['values'][f'chassis_trace_{side}.start_tick_ms']['value'] if f'chassis_trace_{side}.start_tick_ms' in metadata['values'] else rows[0]['tick_ms']
        for r in rows:
            r['time_s'] = (r['tick_ms']-initial_tick)/1000
            r['recovery'] = int(bool(r['flags'] & 2))
            r['liftoff'] = int(bool(r['flags'] & 8))
            r['gyro_body_used'] = r['gyro_used'] * (1 if side=='right' else -1)
            r['pitch_body_used'] = r['pitch_used'] * (1 if side=='right' else -1)
        normal = [r for r in rows if not r['recovery']]
        with (folder/f'startup_short_{side}.csv').open('w', encoding='utf-8', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        s = dict(count=len(rows), interval_ms=3, first_balance=normal[0] if normal else None)
        for label, selected in [('all', rows), ('balance', normal), ('after_0_6s', [r for r in normal if r['time_s']>=.6])]:
            if selected:
                s[label] = {key:stats([r[key] for r in selected]) for key in
                            'length length_target theta theta_rate pitch_raw pitch_body_used gyro_raw gyro_body_used velocity position leg_p leg_d force_raw hip_torque roll_force leg_tp turn_torque wheel_final joint_0 joint_1'.split()}
        s['liftoff_segments'] = segments(rows, lambda r:r['liftoff'])
        s['wheel_suppressed_segments'] = segments(rows, lambda r:not r['recovery'] and abs(r['wheel_before_ground'])>1e-6 and abs(r['wheel_final'])<1e-6)
        s['wheel_saturation_segments'] = segments(rows, lambda r:abs(r['wheel_final'])>=4.499)
        s['force_saturation_segments'] = segments(rows, lambda r:abs(r['force_limited'])>=259.99)
        s['joint_saturation_segments'] = segments(rows, lambda r:max(abs(r['joint_0']),abs(r['joint_1']))>=39.99)
        # Small opposite signs caused by noise must not be counted as meaningful reversals.
        s['gyro_opposite_sign_segments_gt_0_2'] = segments(rows, lambda r:abs(r['gyro_raw'])>.2 and abs(r['gyro_body_used'])>.2 and r['gyro_raw']*r['gyro_body_used']<0)
        raw = np.array([r['gyro_raw'] for r in rows])
        used = np.array([r['gyro_body_used'] for r in rows])
        errors = [(lag, float(np.mean((raw[:-lag or None]-used[lag:])**2))) for lag in range(21)]
        s['gyro_best_shift_ms'] = min(errors, key=lambda x:x[1])[0]*3
        s['gyro_shift_mse'] = errors
        s['zero_speed_target'] = all(r['velocity_target']==0 for r in rows)
        s['first_nonzero_position'] = next((r for r in rows if abs(r['position'])>1e-7), None)
        summary['sides'][side] = s
    (folder/'startup_short_summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    plot(folder, data)
    print(json.dumps({'complete':summary['complete'], 'sides':{side:{key:s[key] for key in
        ['count', 'gyro_best_shift_ms', 'wheel_suppressed_segments', 'wheel_saturation_segments',
         'joint_saturation_segments', 'zero_speed_target', 'first_nonzero_position']} for side,s in summary['sides'].items()}}, indent=2))


def plot(folder, data, *, startup=True):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(7, 2, figsize=(15, 16), sharex=True, constrained_layout=True)
    specs = [(['pitch_raw', 'pitch_body_used'], 'Body pitch (rad)'),
             (['gyro_raw', 'gyro_body_used'], 'Body pitch rate (rad/s)'),
             (['length', 'length_target'], 'Leg length (m)'),
             (['theta', 'theta_rate'], 'Leg angle (rad), rate (rad/s)'),
             (['force_raw', 'roll_force', 'leg_p', 'leg_d'], 'Force requests (N)'),
             (['wheel_before_ground', 'wheel_final'], 'Wheel torque request (Nm)'),
             (['velocity', 'position'], 'Velocity (m/s), position (m)')]
    for col, (side, rows) in enumerate(data.items()):
        t = [r['time_s'] for r in rows]
        balance = next((r['time_s'] for r in rows if not r['recovery']), None) if startup else None
        for ax, (keys, label) in zip(axes[:, col], specs):
            for key in keys:
                ax.plot(t, [r[key] for r in rows], label=key, lw=1)
            if balance is not None:
                ax.axvline(balance, color='black', ls='--', lw=.8)
                ax.axvspan(0, balance, color='gray', alpha=.1)
            for r in rows:
                if r['liftoff']:
                    ax.axvspan(r['time_s'], r['time_s']+.003, color='red', alpha=.1, lw=0)
            ax.grid(alpha=.2)
            ax.set_ylabel(label)
            ax.legend(fontsize=8, loc='best')
        note = 'dashed = balance handoff' if startup else 'terminal window; startup overwritten'
        axes[0,col].set_title(f'{side}: {len(rows)} samples, 3 ms; {note}')
        axes[-1,col].set_xlabel('Seconds since enable')
    fig.savefig(folder/'startup_short_plot.png', dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--partial', action='store_true')
    parser.add_argument('--folder', type=Path, default=Path(__file__).parent/'standing_20261014')
    args = parser.parse_args()
    analyze(args.folder, args.partial)
