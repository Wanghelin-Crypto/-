#ifndef __OBSERVE_TASK_H
#define __OBSERVE_TASK_H


#include "stdint.h"
#include "ins_task.h"
#include "chassisL_task.h"
#include "main.h"


extern void Observe_task(void);
/* Integrate the existing wheel-derived body velocity only while holding position. */
void Chassis_PositionHold_Update(chassis_t *chassis, float body_velocity, float dt);
extern void xvEstimateKF_Init(KalmanFilter_t *EstimateKF);
extern void xvEstimateKF_Update(KalmanFilter_t *EstimateKF ,float acc,float vel);

#endif



