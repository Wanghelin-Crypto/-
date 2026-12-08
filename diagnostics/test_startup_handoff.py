"""Run production recovery/PID functions on the captured startup geometry.

This checks the target handoff and requested support, not physical stability.
"""
import json
import subprocess
import tempfile
from pathlib import Path

from test_standing_control import APP, ROOT, function


def check():
    pid_dir = ROOT / "chassis_001/User/Algorithm/PID"
    library = ROOT / "chassis_001/User/Lib/user_lib.c"
    source = APP / "chassisR_task.c"
    pid_header = (pid_dir / "pid.h").read_text(encoding="utf-8-sig").replace('#include "main.h"', '')
    pid_source = (pid_dir / "pid.c").read_text(encoding="utf-8-sig")
    pid_source = pid_source.replace('#include "pid.h"', '').replace('#include "user_lib.h"', '')
    code = r'''
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <stdio.h>
typedef float fp32;
#define arm_cos_f32 cosf
'''
    # Use the production constants, not test copies of the tuning values.
    for header in (APP / "chassisR_task.h", ROOT / "chassis_001/User/Algorithm/VMC/VMC_calc.h"):
        code += '\n'.join(line for line in header.read_text(encoding="utf-8-sig").splitlines()
                          if line.startswith('#define ') and line.split()[1] in {
                              'pi', 'Mg', 'CHASSIS_BODY_MASS_KG', 'Leg_length', 'Leg_length_min',
                              'Leg_length_max', 'Leg_sbring', 'LEG_PID_KP', 'LEG_PID_KI', 'LEG_PID_KD',
                              'LEG_PID_MAX_OUT', 'LEG_PID_MAX_IOUT', 'VMC_MIN_VERTICAL_SUPPORT'}) + '\n'
    code += pid_header + '\n'
    code += r'''
typedef struct { float wheel_T; } wheel_t;
typedef struct {
    float v_set, x_filter, x_set, turn_set, total_yaw;
    float leg_set, leg_left_set, leg_right_set, myPithR, myPithGyroR;
    uint8_t start_flag, recover_flag;
    wheel_t wheel_motor[2];
} chassis_t;
typedef struct { float L0, theta, phi0, d_phi0, Tp, F0; } vmc_leg_t;
vmc_leg_t left;
uint8_t LegR_Swing_flag, LegL_Swing_flag, LegR_Swing_slope_flag, LegL_Swing_slope_flag;
uint8_t LegR_Swing_Dir, LegL_Swing_start_flag, support_pid_seeded;
uint16_t LegR_waypoint_ticks, LegL_waypoint_ticks, recovery_upright_ticks;
float LegR_Swing_target, LegL_Swing_target, LegR_Swing_slope_value;
float LegR_length_target, LegL_length_target, LegR_length_slope_value, leg_target;
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t mask) { (void)mask; }
void chassis_support_reset(void) { support_pid_seeded = 0; }
'''
    for signature in ('float angle_wrap(', 'void angle_slope_following(', 'void slope_following('):
        code += '\n' + function(library, signature)
    code += '\n' + pid_source
    for signature in ('void mySaturate(', 'static float support_height_pid(', 'static float support_floor(',
                      'float chassis_support_allocate(', 'float chassis_recovery_support(',
                      'float chassis_recovery_length_goal(', 'uint8_t chassis_recovery_arrived(',
                      'void chassis_rollover_target(', 'uint8_t chassisR_RecoverFromRollover('):
        code += '\n' + function(source, signature)
    trace = json.loads((ROOT / "diagnostics/standing_20261014/startup_trace_before.json").read_text(encoding="utf-8"))
    def members(name):
        return {m['name']: m['value'] for m in trace['values'][name]['tree']['members']}
    right = members('chassis_trace_right.first_balance')
    left_trace = members('chassis_trace_left.first_balance')
    code += f'\n#define CAPTURE_R {right["length"]:.10f}f\n#define CAPTURE_L {left_trace["length"]:.10f}f\n'
    code += r'''
static void prepare(chassis_t *chassis, vmc_leg_t *right)
{
    *chassis = (chassis_t){ .start_flag=1, .recover_flag=1, .leg_set=0.19f,
        .myPithR=-0.046f, .myPithGyroR=-1.17f, .v_set=0.8f,
        .x_filter=0.2f, .x_set=0.1f, .total_yaw=1.2f };
    *right = (vmc_leg_t){ .L0=CAPTURE_R, .theta=-0.486f, .d_phi0=4.21f };
    left = (vmc_leg_t){ .L0=CAPTURE_L, .theta=-0.441f, .d_phi0=1.52f };
    LegR_Swing_flag=LegL_Swing_flag=1;
    LegR_Swing_slope_flag=LegL_Swing_slope_flag=2;
    LegR_Swing_target=LegL_Swing_target=-0.3f;
    LegR_length_target=LegL_length_target=Leg_length_min;
}
int main(void)
{
    chassis_t chassis;
    vmc_leg_t right;
    PidTypeDef height={0}, swing={0}, rpid={0}, lpid={0};
    const float gains[]={LEG_PID_KP, LEG_PID_KI, LEG_PID_KD};
    const float swing_gains[]={40.0f, 0.0f, 350.0f};
    PID_init(&height, PID_POSITION, gains, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT);
    PID_init(&swing, PID_POSITION, swing_gains, 70.0f, 0.0f);
    prepare(&chassis, &right);
    assert(chassisR_RecoverFromRollover(&chassis, &right, &height, &swing)==1);
    assert(chassis.recover_flag==0); /* Moving capture must remain possible. */
    assert(fabsf(chassis.leg_set-(CAPTURE_R+CAPTURE_L)*0.5f)<1e-6f);
    assert(chassis.leg_left_set==chassis.leg_right_set);
    assert(chassis.v_set==0 && chassis.x_filter==0 && chassis.x_set==0);
    assert(chassis.turn_set==chassis.total_yaw && leg_target==Leg_length);
    assert(chassis.wheel_motor[0].wheel_T==0); /* Recovery branch is unchanged. */
    PID_init(&rpid, PID_POSITION, gains, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT);
    PID_init(&lpid, PID_POSITION, gains, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT);
    support_pid_seeded=0;
    float br=Mg/cosf(right.theta)+support_height_pid(&rpid, right.L0, chassis.leg_set);
    float bl=Mg/cosf(left.theta)+support_height_pid(&lpid, left.L0, chassis.leg_set);
    assert(rpid.Dout==0 && lpid.Dout==0);
    float fr, fl;
    chassis_support_allocate(br, bl, -5.1f, cosf(right.theta), cosf(left.theta), &fr, &fl);
    assert(-fr*cosf(right.theta)>VMC_MIN_VERTICAL_SUPPORT);
    assert(-fl*cosf(left.theta)>VMC_MIN_VERTICAL_SUPPORT);
    float old_r=Mg/cosf(right.theta)+LEG_PID_KP*(Leg_length_min-right.L0);
    float old_l=Mg/cosf(left.theta)+LEG_PID_KP*(Leg_length_min-left.L0);
    assert(old_r*cosf(right.theta)<VMC_MIN_VERTICAL_SUPPORT);
    assert(old_l*cosf(left.theta)<VMC_MIN_VERTICAL_SUPPORT);
    printf("PASS: captured geometry requested vertical support %.2f/%.2f N (old target %.2f/%.2f N, derivative excluded)\n",
        -fr*cosf(right.theta), -fl*cosf(left.theta), old_r*cosf(right.theta), old_l*cosf(left.theta));
    /* Rise follows the existing command ramp; target motion adds no D kick. */
    support_pid_seeded=1;
    for (int i=0; i<60; ++i) {
        slope_following(&leg_target, &chassis.leg_set, 0.0014f);
        support_height_pid(&rpid, right.L0, chassis.leg_set);
        assert(rpid.Dout==0);
    }
    assert(chassis.leg_set==Leg_length);
    prepare(&chassis, &right);
    left.theta=-0.6f;
    chassisR_RecoverFromRollover(&chassis, &right, &height, &swing);
    assert(chassis.recover_flag==1); /* Both measured-angle gates retained. */
    prepare(&chassis, &right);
    left.L0=NAN;
    chassisR_RecoverFromRollover(&chassis, &right, &height, &swing);
    assert(chassis.recover_flag==1);
    prepare(&chassis, &right);
    chassis.start_flag=0;
    right.Tp=right.F0=chassis.wheel_motor[0].wheel_T=10.0f;
    assert(chassisR_RecoverFromRollover(&chassis, &right, &height, &swing)==0);
    assert(right.Tp==0 && right.F0==0 && chassis.wheel_motor[0].wheel_T==0);
    for (int i=0; i<2; ++i) {
        prepare(&chassis, &right);
        right.L0=left.L0=i ? 0.5f : 0.08f;
        chassisR_RecoverFromRollover(&chassis, &right, &height, &swing);
        assert(chassis.leg_set==(i ? Leg_length_max : Leg_length_min));
    }
    puts("PASS: moving capture, shared measured target, command reset, ramp, derivative seeding, capture gate, invalid length, disabled outputs, bounds");
    puts("This replay does not model contact, joint saturation, or physical rocking.");
}
'''
    with tempfile.TemporaryDirectory(prefix="startup_handoff_") as directory:
        folder = Path(directory)
        cfile, executable = folder / "test.c", folder / "test.exe"
        cfile.write_text(code, encoding="utf-8")
        subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2", str(cfile), "-o", str(executable), "-lm"], check=True)
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    check()
