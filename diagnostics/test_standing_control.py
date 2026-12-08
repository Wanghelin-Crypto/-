"""Execute the production observer/torque functions with native MCU stubs.

No hardware connection. Functions are extracted from C, not reimplemented.
"""
import ctypes as c
import _ctypes
import math
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "chassis_001/User/APP"


def function(path, signature):
    source = path.read_text(encoding="utf-8-sig")
    start = source.index(signature)
    opening = source.index("{", start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


class Chassis(c.Structure):
    _fields_ = [(name, c.c_float) for name in
                "v_set v_filter x_filter x_set myPithR myPithL myPithGyroR myPithGyroL".split()] + [
                (name, c.c_uint8) for name in
                "start_flag start_time_flag recover_flag jump_flag left_liftoff_flag right_liftoff_flag".split()]


class Leg(c.Structure):
    _fields_ = [("d_theta", c.c_float), ("d_L0", c.c_float)]


class INS(c.Structure):
    _fields_ = [("Yaw", c.c_float), ("MotionAccel_n", c.c_float * 3)]


class Debug(c.Structure):
    _fields_ = [(name, c.c_float) for name in "wheel_velocity fused_velocity forward_acceleration".split()] + [
               ("hold_stable_ticks", c.c_uint16), ("hold_quiet_ticks", c.c_uint16),
               ("wheel_feedback_active", c.c_uint8), ("position_hold_active", c.c_uint8),
               ("hold_push_armed", c.c_uint8)]


STUBS = r"""
#include <stdint.h>
#include <math.h>
typedef struct {
    float v_set, v_filter, x_filter, x_set, myPithR, myPithL, myPithGyroR, myPithGyroL;
    uint8_t start_flag, start_time_flag, recover_flag, jump_flag, left_liftoff_flag, right_liftoff_flag;
} chassis_t;
typedef struct { float d_theta, d_L0; } vmc_leg_t;
typedef struct { float Yaw, MotionAccel_n[3]; } INS_t;
typedef struct {
    float wheel_velocity, fused_velocity, forward_acceleration;
    uint16_t hold_stable_ticks;
    uint16_t hold_quiet_ticks;
    uint8_t wheel_feedback_active, position_hold_active, hold_push_armed;
} chassis_observer_debug_t;
chassis_observer_debug_t chassis_observer_debug;
vmc_leg_t right, left;
volatile uint8_t chassis_motion_active;
uint8_t step_flag, chassis_control_mode;
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t irq) { (void)irq; }
#define arm_sin_f32 sinf
#define arm_cos_f32 cosf
"""


def check_native():
    signatures = ["float Chassis_ForwardAcceleration(", "void Chassis_VelocityFeedback_Update(", "void Chassis_PositionHold_Update("]
    code = STUBS + "\n" + "\n".join(function(APP / "observe_task.c", s) for s in signatures)
    code += "\n" + function(APP / "chassisR_task.c", "float chassis_wheel_torque_compensate(")
    with tempfile.TemporaryDirectory(prefix="standing_control_") as folder:
        folder = Path(folder)
        (folder / "test.c").write_text(code, encoding="utf-8")
        subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-shared", "-O2",
                        str(folder / "test.c"), "-o", str(folder / "test.dll"), "-lm"], check=True)
        dll = c.CDLL(str(folder / "test.dll"))
        feedback = dll.Chassis_VelocityFeedback_Update
        feedback.argtypes = [c.POINTER(Chassis), c.c_float, c.c_float, c.c_float]
        hold = dll.Chassis_PositionHold_Update
        hold.argtypes = [c.POINTER(Chassis), c.c_float, c.c_float]
        acceleration = dll.Chassis_ForwardAcceleration
        acceleration.argtypes = [c.POINTER(INS)]
        acceleration.restype = c.c_float
        torque = dll.chassis_wheel_torque_compensate
        torque.argtypes = [c.c_float]
        torque.restype = c.c_float
        dbg = Debug.in_dll(dll, "chassis_observer_debug")
        mode = c.c_uint8.in_dll(dll, "chassis_control_mode")
        moving = c.c_uint8.in_dll(dll, "chassis_motion_active")
        right = Leg.in_dll(dll, "right")
        chassis = Chassis(start_flag=1)
        mode.value = 3
        for _ in range(1000):
            feedback(c.byref(chassis), 0., -.018, .003)
        assert abs(chassis.v_filter) < 1e-6, "stationary speed must reject constant fused offset"
        assert dbg.wheel_feedback_active
        for _ in range(1000):
            feedback(c.byref(chassis), .002, -.018, .003)
        assert abs(chassis.v_filter - .002) < 1e-6, "slow real drift must not enter a deadband"
        feedback(c.byref(chassis), float("nan"), float("nan"), .003)
        assert math.isfinite(chassis.v_filter)
        moving.value = 1
        chassis.v_set = .1
        feedback(c.byref(chassis), .08, .12, .003)
        assert abs(chassis.v_filter - .12) < 1e-6
        assert not dbg.wheel_feedback_active
        moving.value = 0
        chassis.v_set = 0
        mode.value = 4
        feedback(c.byref(chassis), .08, .12, .003)
        assert abs(chassis.v_filter - .12) < 1e-6, "spin retains fused estimator"
        mode.value = 3
        for yaw in (0., math.pi/4, math.pi/2, math.pi, -math.pi/2):
            ins = INS(yaw, (c.c_float * 3)(-.4*math.sin(yaw), .4*math.cos(yaw), 0))
            assert abs(acceleration(c.byref(ins)) - .4) < 1e-6, "forward acceleration must be yaw invariant"
        # During rising, neither wheel motion nor an unsettled leg acquires hold.
        right.d_L0 = .2
        for _ in range(100):
            hold(c.byref(chassis), .1, .003)
        assert not dbg.position_hold_active and chassis.x_filter == 0
        right.d_L0 = 0
        for _ in range(49):
            hold(c.byref(chassis), .1, .003)
        assert not dbg.position_hold_active
        hold(c.byref(chassis), .1, .003)
        assert dbg.position_hold_active and chassis.x_filter == 0
        # The post-capture quiet window must complete before a push is
        # allowed to become a position error.
        chassis.myPithGyroR = 1
        right.d_theta = 2
        for _ in range(50):
            hold(c.byref(chassis), .1, .003)
        assert dbg.hold_push_armed
        for _ in range(10):
            hold(c.byref(chassis), 2., .003)
        assert dbg.position_hold_active and abs(chassis.x_filter - .06) < 1e-6
        before = chassis.x_filter
        hold(c.byref(chassis), float("nan"), .003)
        hold(c.byref(chassis), .1, float("nan"))
        assert chassis.x_filter == before
        # Every explicit lifecycle transition releases the reference.
        for flag in ("start_time_flag", "recover_flag", "jump_flag", "left_liftoff_flag", "right_liftoff_flag"):
            chassis.x_filter = .2
            dbg.position_hold_active = 1
            setattr(chassis, flag, 1)
            hold(c.byref(chassis), .2, .003)
            assert chassis.x_filter == 0 and not dbg.position_hold_active, flag
            setattr(chassis, flag, 0)
        chassis.x_filter = .2
        chassis.start_flag = 0
        hold(c.byref(chassis), .2, .003)
        assert chassis.x_filter == 0 and not dbg.position_hold_active
        chassis.start_flag = 1
        moving.value = 1
        chassis.x_filter = .2
        hold(c.byref(chassis), .2, .003)
        assert chassis.x_filter == 0 and not dbg.position_hold_active
        for t in (-3., -.6, -.30001, -.3, -.1, 0., .1, .3, .30001, .6, 3.):
            assert abs(torque(t) + torque(-t)) < 1e-6, "compensation must be symmetric"
        assert abs(torque(.30001) - torque(.29999)) < .0001, "no torque jump at threshold"
        assert abs(torque(.1)-.1) < 1e-6
        assert abs(torque(3.)-3.3) < 1e-6
        assert torque(float("nan")) == 0
        print("PASS: stationary bias rejection, real slow drift, motion/spin, yaw projection, stand-up acquisition, push retention, invalid samples, lifecycle reset, continuous symmetric torque")
        _ctypes.FreeLibrary(dll._handle)


def check_linear_delay():
    import importlib.util
    import numpy as np
    spec = importlib.util.spec_from_file_location("rebuild_lqr", ROOT / "chassis_001/simulation/rebuild_lqr.py")
    model = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(model)
    import re
    src = (APP / "chassisR_task.c").read_text(encoding="utf-8-sig")
    block = src.split("float Poly_Coefficient[12][4]={", 1)[1].split("};", 1)[0]
    coeff = np.array([float(x) for x in re.findall(r"[-+]?\d+\.\d+", block)]).reshape(12, 4)
    alpha = .003/(.020+.003)
    worst = 0
    for length in np.linspace(.10, .46, 37):
        a, b = model.model(length, 16.85)
        ad, bd = model.discrete(a, b)
        conversion = np.eye(6)
        conversion[2, 0] = conversion[3, 1] = length
        speed_measure = conversion[3]
        for power in (.6, .8, 1.):
            k = model.firmware_gain(coeff, length)
            scale = np.diag([1, 1, power, 2.5*power, 1, 1])
            gain_v = k[:, 3]*2.5*power
            scale[3, 3] = 0
            plant = ad - bd @ (k @ scale @ conversion + np.outer(gain_v, alpha*speed_measure))
            augmented = np.zeros((7, 7))
            augmented[:6, :6] = plant
            augmented[:6, 6] = -bd @ gain_v*(1-alpha)
            augmented[6, :6] = alpha*speed_measure
            augmented[6, 6] = 1-alpha
            radius = max(abs(np.linalg.eigvals(augmented)))
            assert radius < 1, (length, power, radius)
            worst = max(worst, radius)
    print(f"PASS: fixed-length linear sensitivity with 20 ms velocity filter, 111 cases; worst discrete radius={worst:.9f}")
    print("Model excludes contact, friction, sampling jitter and hardware sign verification; this is not a physical rocking test.")


if __name__ == "__main__":
    check_native()
    check_linear_delay()
