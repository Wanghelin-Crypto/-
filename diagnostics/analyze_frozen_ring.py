"""Validate chronological frozen ring data, including wrapped/overwritten captures."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from analyze_startup_capture import plot, segments, stats


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--folder', type=Path, required=True)
    args = parser.parse_args()
    folder = args.folder
    meta = json.loads((folder / 'metadata.json').read_text(encoding='utf-8-sig'))
    fixed = json.loads((folder / 'fixed.json').read_text(encoding='utf-8-sig'))
    terminal = json.loads((folder / 'terminal_confirmation.json').read_text(encoding='utf-8-sig'))
    expected_hash = meta['elf']['sha256']
    assert fixed['elf']['sha256'] == expected_hash
    assert terminal['elf']['sha256'] == expected_hash
    assert terminal['values']['chassis_move.start_flag']['value'] == 0
    assert all(meta['values'][name]['value'] == value['value']
               for name, value in terminal['values'].items() if name in meta['values'])
    indices = {'right': {}, 'left': {}}
    for path in sorted(folder.glob('short_chunk_*.json')):
        data = json.loads(path.read_text(encoding='utf-8-sig'))
        assert data['elf']['sha256'] == expected_hash, path
        for name, value in data['values'].items():
            side = 'right' if 'right' in name else 'left'
            for element in value['tree']['elements']:
                assert len(element['members']) == 35, path
                row = {m['name']: m['value'] for m in element['members']}
                assert all(isinstance(v, (int, float)) and np.isfinite(v) for v in row.values()), path
                assert element['index'] not in indices[side], path
                indices[side][element['index']] = row
    summary = {'elf_sha256': expected_hash, 'terminal_metadata_unchanged': True, 'sides': {}}
    plotted = {}
    for side, indexed in indices.items():
        def m(field):
            return meta['values'][f'chassis_trace_{side}.{field}']['value']
        count, total, head = m('count'), m('total'), m('head')
        assert m('active') == 0 and m('update_seq') % 2 == 0
        assert fixed['values'][f'chassis_trace_{side}.epoch']['value'] == m('epoch')
        assert fixed['values'][f'chassis_trace_{side}.update_seq']['value'] == m('update_seq')
        assert len(indexed) == count
        rows = sorted(indexed.values(), key=lambda r: r['cycle'])
        assert [r['cycle'] for r in rows] == list(range(total-count+1, total+1))
        for i, row in indexed.items():
            assert i == (row['cycle'] - 1) % 512
        assert head == total % 512
        assert np.all(np.diff([r['tick_ms'] for r in rows]) == 3)
        for row in rows:
            row['time_s'] = (row['tick_ms'] - m('start_tick_ms')) / 1000
            row['recovery'] = int(bool(row['flags'] & 2))
            row['liftoff'] = int(bool(row['flags'] & 8))
            row['gyro_body_used'] = row['gyro_used'] * (1 if side == 'right' else -1)
            row['pitch_body_used'] = row['pitch_used'] * (1 if side == 'right' else -1)
        with (folder / f'frozen_{side}.csv').open('w', encoding='utf-8', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        s = dict(epoch=m('epoch'), count=count, total=total,
                 enable_duration_ms=m('stop_tick_ms')-m('start_tick_ms'),
                 captured_time_s=[rows[0]['time_s'], rows[-1]['time_s']],
                 startup_complete=rows[0]['cycle']==1,
                 zero_speed_target=all(r['velocity_target']==0 for r in rows),
                 last=rows[-1])
        for key in rows[0]:
            if key not in ('flags', 'cycle', 'tick_ms', 'roll_tick_ms'):
                s[key] = stats([r[key] for r in rows])
        s['pitch_span_deg'] = np.degrees(s['pitch_raw']['max']-s['pitch_raw']['min'])
        normal = [r for r in rows if not r['recovery']]
        if normal:
            s['normal_stats'] = {key: stats([r[key] for r in normal]) for key in
                ('pitch_raw', 'gyro_raw', 'gyro_body_used', 'theta', 'theta_rate',
                 'length', 'length_rate', 'velocity', 'position', 'leg_tp',
                 'hip_torque', 'roll_force', 'turn_torque', 'wheel_final')}
            s['first_nonzero_position'] = next((r for r in normal if abs(r['position']) > 1e-7), None)
        for label, predicate in {
            'wheel_saturation': lambda r: abs(r['wheel_final']) >= 4.499,
            'wheel_suppressed': lambda r: not r['recovery'] and abs(r['wheel_before_ground']) > 1e-6 and abs(r['wheel_final']) < 1e-6,
            'low_support': lambda r: r['liftoff'],
            'force_saturation': lambda r: abs(r['force_limited']) >= 259.99,
            'joint_saturation': lambda r: max(abs(r['joint_0']),abs(r['joint_1'])) >= 39.99,
            'normal_leg_tp_saturation': lambda r: not r['recovery'] and abs(r['leg_tp']) >= 39.99,
            'normal_yaw_limit': lambda r: not r['recovery'] and abs(r['turn_torque']) >= .999,
            'gyro_opposite_sign_gt_0_2': lambda r: abs(r['gyro_raw'])>.2 and abs(r['gyro_body_used'])>.2 and r['gyro_raw']*r['gyro_body_used']<0,
        }.items():
            s[label+'_segments'] = segments(rows, predicate)
            s[label+'_duration_ms'] = sum(x['duration_ms'] for x in s[label+'_segments'])
        for phase in ('first', 'first_balance'):
            name = f'chassis_trace_{side}.{phase}'
            tree = fixed['values'][name]['tree']
            snap = {m['name']: m['value'] for m in tree['members']}
            snap['time_s'] = (snap['tick_ms']-m('start_tick_ms')) / 1000
            s[phase] = snap
        # Low-motion terminal data does not establish startup gyro lag.
        raw = np.array([r['gyro_raw'] for r in rows])
        used = np.array([r['gyro_body_used'] for r in rows])
        error = [(lag*3, float(np.mean((raw[:-lag or None]-used[lag:])**2))) for lag in range(21)]
        s['gyro_best_shift_ms'] = min(error, key=lambda x:x[1])[0]
        s['gyro_shift_scope'] = 'complete startup' if s['startup_complete'] else 'terminal window only'
        summary['sides'][side] = s
        plotted[side] = rows
    (folder/'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    plot(folder, plotted, startup=all(s['startup_complete'] for s in summary['sides'].values()))
    print(json.dumps({side: {key:s[key] for key in
        ('enable_duration_ms', 'captured_time_s', 'startup_complete', 'pitch_span_deg',
         'velocity', 'position', 'wheel_final', 'zero_speed_target',
         'wheel_saturation_duration_ms', 'wheel_suppressed_duration_ms')}
        for side,s in summary['sides'].items()}, indent=2))


if __name__ == '__main__':
    main()
