from pathlib import Path
import struct
import hashlib

p = Path(__file__).parent
elf = (p.parent.parent / 'chassis_001/MDK-ARM/CtrlBoard-H7_IMU/CtrlBoard-H7_IMU.axf').read_bytes()
flash = (p / 'flash.bin').read_bytes()
print('FLASH_MATCH', flash == elf[0x34:0x34 + len(flash)])
print('FLASH_SHA256', hashlib.sha256(flash).hexdigest())
names = ('tick_ms cycle flags length length_target length_rate theta theta_rate '
         'pitch_raw pitch_used gyro_raw gyro_used velocity velocity_target position '
         'leg_p leg_d force_raw force_limited hip_torque roll_force leg_tp turn_torque '
         'wheel_before_ground wheel_final joint_0 joint_1 speed_pid position_target '
         'normal_length_target roll_angle roll_rate roll_request centrifugal roll_tick_ms').split()
headers = 'magic version sample_bytes capacity epoch active head count total start_tick_ms stop_tick_ms first_valid balance_valid update_seq'.split()
for filename in ['ram_a.bin', 'ram_b.bin']:
    ram = (p / filename).read_bytes()
    print(filename, 'tick', struct.unpack_from('<I', ram, 0x40)[0], 'nonzero', sum(x != 0 for x in ram))
    ch = 0x8a74
    print('STATE', {'mode': ram[0x35c], 'start': ram[ch+436], 'recover': ram[ch+439],
                    'liftoff_R': ram[ch+440], 'liftoff_L': ram[ch+441],
                    'v_set': struct.unpack_from('<f', ram, ch+304)[0],
                    'v_filter': struct.unpack_from('<f', ram, ch+368)[0],
                    'FN_R': struct.unpack_from('<f', ram, 0x89c8+164)[0],
                    'FN_L': struct.unpack_from('<f', ram, 0x885c+164)[0],
                    'leg_flag_R': ram[0x89c8+169], 'leg_flag_L': ram[0x885c+169],
                    'pitch_offset': struct.unpack_from('<f', ram, 0x2b0)[0],
                    'power_limit': struct.unpack_from('<f', ram, 0x2a0)[0]})
    for side, address in [('R', 0x8ee0), ('L', 0x1a830)]:
        header = dict(zip(headers, struct.unpack_from('<14I', ram, address)))
        print(side, header)
        if header['magic'] != 0x43545231 or header['sample_bytes'] != 140 or header['capacity'] != 512:
            continue
        for label, offset in [('FIRST', 56), ('FIRST_BALANCE', 196), ('LAST', 336 + ((header['head'] - 1) % 512) * 140)]:
            print(label, dict(zip(names, struct.unpack_from('<III31fI', ram, address + offset))))
        samples = [dict(zip(names, struct.unpack_from('<III31fI', ram, address+336+i*140))) for i in range(512)]
        samples = [s for s in samples if 0 < s['cycle'] <= header['total'] and header['total']-s['cycle'] < 512]
        print('WINDOW', {'samples':len(samples), 'liftoff':sum(bool(s['flags'] & 8) for s in samples),
                         'wheel_zero':sum(s['wheel_final']==0 for s in samples),
                         'target_velocity_min':min(s['velocity_target'] for s in samples),
                         'target_velocity_max':max(s['velocity_target'] for s in samples)})
