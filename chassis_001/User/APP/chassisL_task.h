#ifndef __CHASSISL_TASK_H
#define __CHASSISL_TASK_H

#include "main.h"
#include "dm8009_drv.h"
#include "chassisR_task.h"




extern void ChassisL_task(void);

extern void ChassisL_init(chassis_t *chassis,vmc_leg_t *vmc,PidTypeDef *legl);
extern void LegSwingL_pid_init(PidTypeDef *LegSwing_pid);
extern uint8_t chassisL_RecoverFromRollover(chassis_t *chassis,vmc_leg_t *vmcl,PidTypeDef *leg,PidTypeDef *LegSwing);
extern void chassisL_feedback_update(chassis_t *chassis,vmc_leg_t *vmc,INS_t *ins);
extern void chassisL_control_loop(chassis_t *chassis,vmc_leg_t *vmcl,INS_t *ins,float *LQR_K,PidTypeDef *leg,PidTypeDef *LegSwing);
extern void jump_loop_l(chassis_t *chassis,vmc_leg_t *vmcl,PidTypeDef *leg);
extern void chassisL_DetectFall(void);
#endif



