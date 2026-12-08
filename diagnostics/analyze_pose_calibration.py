"""Reconstruct disabled-pose feedback without accessing or modifying hardware.

Physical alignment comes from the operator, not an independent angle sensor.
This reports discrepancies; it does not infer safe firmware calibration values.
"""
import argparse
import json
import math
from pathlib import Path


def geometry(phi1, phi4, calibration):
    xb, yb = .2 * math.cos(phi1), .2 * math.sin(phi1)
    xd, yd = .2 * math.cos(phi4), .2 * math.sin(phi4)
    a, b = .5 * (xd - xb), .5 * (yd - yb)
    c = (xd - xb)**2 + (yd - yb)**2
    radicand = a*a + b*b - c*c
    if radicand < 0:
        raise ValueError(f'Invalid five-bar geometry: {radicand}')
    phi2 = 2 * math.atan2(b + math.sqrt(radicand), a + c)
    xc, yc = xb + .25 * math.cos(phi2), yb + .25 * math.sin(phi2)
    geometric_angle = math.atan2(yc, xc)
    return dict(length_m=math.hypot(xc, yc), geometric_phi0_rad=geometric_angle,
                controller_phi0_rad=geometric_angle + calibration,
                x_m=xc, y_m=yc)


def snapshot(path):
    data = json.loads(path.read_text(encoding='utf-8-sig'))
    def value(name):
        return data['values'][name]['value']
    if value('chassis_move.start_flag') != 0:
        raise ValueError('Pose reading was not disabled')
    pos = [value(f'chassis_move.joint_motor[{i}].para.pos') for i in range(4)]
    pitch = value('INS.Pitch')
    result = dict(path=str(path), source=data['source'], timestamp=data['timestamp'],
                  elf_sha256=data['elf']['sha256'], disabled=True,
                  pitch_deg=math.degrees(pitch), roll_deg=math.degrees(value('INS.Roll')),
                  motor_position_rad=pos, sides={})
    for side, ids, sign, calibration in [('right', (0, 1), -1, .12),
                                        ('left', (3, 2), 1, 0)]:
        phi1, phi4 = [math.pi/2 + sign*pos[i]*.25 for i in ids]
        model = geometry(phi1, phi4, calibration)
        theta = math.pi/2 + pitch - model['controller_phi0_rad']
        measured_theta = value(f'{side}.theta')
        model.update(theta_rad=theta, theta_deg=math.degrees(theta),
                     observed_theta_deg=math.degrees(measured_theta),
                     observed_length_m=value(f'{side}.L0'),
                     theta_reconstruction_error_rad=theta-measured_theta,
                     length_reconstruction_error_m=model['length_m']-value(f'{side}.L0'),
                     phi1_reconstruction_error_rad=phi1-value(f'{side}.phi1'),
                     phi4_reconstruction_error_rad=phi4-value(f'{side}.phi4'))
        # CMSIS arm_sin/cos use an interpolated lookup table in the firmware.
        if abs(model['theta_reconstruction_error_rad']) > .001 or abs(model['length_reconstruction_error_m']) > .001:
            raise ValueError(f'{side}: snapshot/source geometry mismatch')
        result['sides'][side] = model
    result['calculated_theta_difference_deg'] = (
        result['sides']['right']['observed_theta_deg'] - result['sides']['left']['observed_theta_deg'])
    result['calculated_length_difference_mm'] = 1000*(value('right.L0')-value('left.L0'))
    result['leg_coordination_request_nm'] = value('chassis_move.leg_tp')
    result['motor_decode_error_rad'] = [
        -12.5+25*value(f'chassis_move.joint_motor[{i}].para.p_int')/65535-pos[i]
        for i in range(4)]
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--aligned', type=Path, required=True)
    parser.add_argument('--right-forward', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    aligned = snapshot(args.aligned)
    report = dict(
        physical_pose='Operator reports level body, both wheel axles directly below their hip axes, approximately equal leg lengths.',
        limitations='Running reads are not atomic. Actual mechanical angles, gear ratio and motor protocol ranges are not independently measured. A firmware decode match only verifies software consistency.',
        calibration_policy='No offsets or signs are applied from these samples. Confirm physical geometry and motor configuration before selecting a firmware correction.',
        aligned=aligned)
    if args.right_forward:
        moved = snapshot(args.right_forward)
        if moved['elf_sha256'] != aligned['elf_sha256']:
            raise ValueError('ELF changed between pose samples')
        report['right_forward'] = moved
        report['change'] = dict(
            physical_action='Requested/operator-reported right wheel forward movement with body level and left leg held; measured pose drift is reported separately.',
            pitch_delta_deg=moved['pitch_deg']-aligned['pitch_deg'],
            roll_delta_deg=moved['roll_deg']-aligned['roll_deg'],
            motor_position_delta_rad=[b-a for a,b in zip(aligned['motor_position_rad'],moved['motor_position_rad'])],
            sides={s:dict(theta_delta_deg=moved['sides'][s]['observed_theta_deg']-aligned['sides'][s]['observed_theta_deg'],
                          length_delta_mm=1000*(moved['sides'][s]['observed_length_m']-aligned['sides'][s]['observed_length_m']))
                   for s in ('right','left')})
        change = report['change']
        change['suitable_for_isolated_direction_calibration'] = (
            abs(change['pitch_delta_deg']) < 2 and abs(change['roll_delta_deg']) < 2 and
            abs(change['sides']['left']['theta_delta_deg']) < 1 and
            abs(change['sides']['left']['length_delta_mm']) < 5)
    args.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
