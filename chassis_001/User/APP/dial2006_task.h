#ifndef DIAL2006_TASK_H
#define DIAL2006_TASK_H

#include "main.h"

/*
 * RM2006 uses the same DJI CAN current protocol as RM3508.
 * Change these values to match the wiring and the motor address.
 */
#define DIAL2006_CAN_HANDLE hfdcan1
#define DIAL2006_MOTOR_ID   1u
#define DIAL2006_CURRENT    3500
#define DIAL2006_PERIOD_MS  5u

void Dial2006_Task(void const *argument);

#endif
