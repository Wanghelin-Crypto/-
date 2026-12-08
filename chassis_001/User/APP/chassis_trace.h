#ifndef CHASSIS_TRACE_H
#define CHASSIS_TRACE_H

#include <stdint.h>

#define CHASSIS_TRACE_MAGIC 0x43545231u
#define CHASSIS_TRACE_CAPACITY 512u
#define CHASSIS_TRACE_RIGHT 0u
#define CHASSIS_TRACE_LEFT 1u

/* flags: bit 0 started at entry; bit 1 recovery branch executed;
 * bit 2 recovery at exit; bit 3 liftoff; bit 4 spin; bit 5 step;
 * bit 6 enabled at exit; bits 8..15 jump status; bits 16..23 remote mode. */
typedef struct {
    uint32_t tick_ms;
    uint32_t cycle; /* Zero while being written; commit this word last. */
    uint32_t flags;
    float length, length_target, length_rate, theta, theta_rate;
    float pitch_raw, pitch_used, gyro_raw, gyro_used;
    float velocity, velocity_target, position;
    float leg_p, leg_d, force_raw, force_limited, hip_torque;
    float roll_force, leg_tp, turn_torque;
    float wheel_before_ground, wheel_final, joint_0, joint_1;
    float speed_pid, position_target, normal_length_target;
    float roll_angle, roll_rate, roll_request, centrifugal;
    uint32_t roll_tick_ms;
} chassis_trace_sample_t;

/* Published with now_roll_set inside the existing leg-task scheduling guard. */
typedef struct {
    float angle, rate, request, applied;
    uint32_t tick_ms;
} chassis_roll_debug_t;

extern chassis_roll_debug_t chassis_roll_debug;

/* Individual symbols are easier to add directly in ELF watch lists. */
#define CHASSIS_LQR_CHANNELS(side) \
    extern volatile float lqr_##side##_wheel_theta; \
    extern volatile float lqr_##side##_wheel_theta_rate; \
    extern volatile float lqr_##side##_wheel_position; \
    extern volatile float lqr_##side##_wheel_speed_pid; \
    extern volatile float lqr_##side##_wheel_pitch; \
    extern volatile float lqr_##side##_wheel_pitch_rate; \
    extern volatile float lqr_##side##_wheel_sum; \
    extern volatile float lqr_##side##_hip_theta; \
    extern volatile float lqr_##side##_hip_theta_rate; \
    extern volatile float lqr_##side##_hip_position; \
    extern volatile float lqr_##side##_hip_speed_pid; \
    extern volatile float lqr_##side##_hip_pitch; \
    extern volatile float lqr_##side##_hip_pitch_rate; \
    extern volatile float lqr_##side##_hip_sum; \
    extern volatile uint32_t lqr_##side##_tick_ms; \
    extern volatile uint8_t lqr_##side##_active

CHASSIS_LQR_CHANNELS(right);
CHASSIS_LQR_CHANNELS(left);
#undef CHASSIS_LQR_CHANNELS

typedef struct {
    uint32_t magic, version, sample_bytes, capacity;
    uint32_t epoch, active, head, count, total;
    uint32_t start_tick_ms, stop_tick_ms, first_valid, balance_valid;
    uint32_t update_seq; /* Odd during metadata/sample update, even when stable. */
    chassis_trace_sample_t first;
    chassis_trace_sample_t first_balance;
    chassis_trace_sample_t samples[CHASSIS_TRACE_CAPACITY];
} chassis_trace_ring_t;

extern volatile chassis_trace_ring_t chassis_trace_right;
extern volatile chassis_trace_ring_t chassis_trace_left;

volatile chassis_trace_ring_t *chassis_trace_begin(uint32_t side,
    uint32_t enabled, uint32_t tick_ms, chassis_trace_sample_t *sample);
void chassis_trace_commit(volatile chassis_trace_ring_t *ring,
    const chassis_trace_sample_t *sample);

#endif
