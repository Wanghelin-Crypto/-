#ifndef __OBSERVE_TASK_H
#define __OBSERVE_TASK_H


#include "stdint.h"
#include "ins_task.h"
#include "chassisL_task.h"
#include "main.h"


extern void Observe_task(void);
typedef struct {
    float wheel_velocity;
    float fused_velocity;
    float forward_acceleration;
    uint16_t hold_stable_ticks;
    uint16_t hold_quiet_ticks;
    uint8_t wheel_feedback_active;
    uint8_t position_hold_active;
    uint8_t hold_push_armed;
} chassis_observer_debug_t;
extern chassis_observer_debug_t chassis_observer_debug;
float Chassis_ForwardAcceleration(const INS_t *ins);
void Chassis_VelocityFeedback_Update(chassis_t *chassis, float wheel_velocity,
                                    float fused_velocity, float dt);
/* Integrate the existing wheel-derived body velocity only while holding position. */
void Chassis_PositionHold_Update(chassis_t *chassis, float body_velocity, float dt);
extern void xvEstimateKF_Init(KalmanFilter_t *EstimateKF);
extern void xvEstimateKF_Update(KalmanFilter_t *EstimateKF ,float acc,float vel);

#endif



