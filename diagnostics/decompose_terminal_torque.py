"""Offline LQR replay for a neutral mode-3 frozen trace, with residual checks.

Power scale is inferred from the recorded torque; it is not a hardware reading.
No target access or parameter writes.
"""
import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--folder', type=Path, required=True)
    folder = parser.parse_args().folder
    root = Path(__file__).resolve().parents[1]
    source = (root/'chassis_001/User/APP/chassisR_task.c').read_text(encoding='utf-8-sig')
    block = source.split('float Poly_Coefficient[12][4]={', 1)[1].split('};', 1)[0]
    coefficients = np.array([float(v) for v in re.findall(r'[-+]?\d+\.\d+', block)]).reshape(12, 4)
    data = {}
    for side in ('right', 'left'):
        with (folder/f'frozen_{side}.csv').open(encoding='utf-8', newline='') as f:
            data[side] = [{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
        assert all(int(r['flags']) >> 16 & 255 == 3 and
                   int(r['flags']) & (2|4|8|16|32) == 0 and
                   r['velocity_target'] == 0 for r in data[side])
    assert [r['tick_ms'] for r in data['right']] == [r['tick_ms'] for r in data['left']]
    length = {side:np.array([r['length'] for r in rows]) for side,rows in data.items()}
    mean_length = (length['left']+length['right'])/2
    theta_offset = -.2356*mean_length+.098173
    terms = {}
    power = {}
    for side,rows in data.items():
        gain_length = mean_length if side == 'right' else length[side]
        gains = np.array([np.polyval(c, gain_length) for c in coefficients])
        sign = -1 if side == 'right' else 1
        def a(key):
            return np.array([r[key] for r in rows])
        # Pitch and gyro in the trace retain each side's firmware sign.
        pitch_state = -a('pitch_used') if side == 'right' else a('pitch_used')
        gyro_state = -a('gyro_used') if side == 'right' else a('gyro_used')
        terms[side] = dict(
            theta=sign*gains[0]*(a('theta')+theta_offset),
            theta_rate=sign*gains[1]*a('theta_rate'),
            position=sign*gains[2]*(-a('position')),
            speed=sign*gains[3]*a('speed_pid'),
            pitch=sign*gains[4]*(pitch_state+.02),
            gyro=sign*gains[5]*gyro_state,
            yaw=-a('turn_torque'))
        unscaled = terms[side]
        fixed = sum(unscaled[k] for k in ('theta','theta_rate','pitch','gyro','yaw'))
        dynamic = unscaled['position']+unscaled['speed']
        power[side] = (a('wheel_final')-fixed)/dynamic
    # Least-squares common constant scale; assert consistency of the replay.
    dynamic = np.concatenate([terms[s]['position']+terms[s]['speed'] for s in terms])
    residual = np.concatenate([
        np.array([r['wheel_final'] for r in data[s]]) -
        sum(terms[s][k] for k in ('theta','theta_rate','pitch','gyro','yaw')) for s in terms])
    inferred = float(dynamic @ residual / (dynamic @ dynamic))
    report = dict(
        assumptions='Neutral mode 3, pitch offset -0.02, Spin_T=0, no standing friction compensation; source coefficients match tested firmware.',
        limitation='Controller replay attributes requested torque, not physical motor torque or the cause of oscillation. Power is inferred, not independently measured.',
        inferred_common_power_scale=inferred, sides={})
    assert .599 <= inferred <= 1.001
    for side,part in terms.items():
        part['position'] *= inferred
        part['speed'] *= inferred
        replay = sum(part.values())
        error = replay - np.array([r['wheel_final'] for r in data[side]])
        rms = float(np.sqrt(np.mean(error**2)))
        assert rms < .003, (side,rms)
        report['sides'][side] = dict(
            replay_rms_error_nm=rms,
            replay_max_error_nm=float(np.max(np.abs(error))),
            terms_nm={k:dict(mean=float(np.mean(v)), sd=float(np.std(v)),
                            min=float(np.min(v)), max=float(np.max(v))) for k,v in part.items()})
        rows = data[side]
        with (folder/f'torque_terms_{side}.csv').open('w',encoding='utf-8',newline='') as f:
            writer = csv.DictWriter(f,fieldnames=['time_s',*part,'replay','observed','error'])
            writer.writeheader()
            for i,row in enumerate(rows):
                writer.writerow(dict(time_s=row['time_s'],**{k:v[i] for k,v in part.items()},
                                     replay=replay[i],observed=row['wheel_final'],error=error[i]))
    (folder/'torque_decomposition.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
