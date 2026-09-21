#ifndef __DR16_TASK_H
#define __DR16_TASK_H

#include "main.h"
#include "chassisR_task.h"
#include "ins_task.h"
#include "usart.h"

#define BUFF_SIZE 18

extern uint8_t rx_buff[BUFF_SIZE * 2];
extern volatile uint8_t chassis_control_mode;
/* Valid enabled translation request: both normal and spin modes use X/Y. */
extern volatile uint8_t chassis_motion_active;
/* Desired chassis heading relative to its current heading, in radians. */
extern float chassis_motion_heading;
#define CHASSIS_MOTION_DEADBAND 30 /* CAN normalized axes: -1000..1000. */
extern float RelativeAngle;

typedef struct {
    int16_t CH1;
    int16_t CH2;
    int16_t CH3;
    int16_t CH4;
    uint8_t SW1;
    uint8_t SW2;
    uint8_t last_SW1;
    uint8_t last_SW2;   
}DR16_t;
typedef struct {
    uint8_t mode;
    uint8_t last_mode;
    int16_t Speed_X;
    int16_t Speed_Y;
    int16_t Speed_Z; /* CAN 0x401: height rate -660..660; zero holds height. */
    int16_t RelativeAngle;
}Host_Ctrl_t;
typedef struct {
    int16_t Booster_Speed_L;
    int16_t Booster_Speed_R;
    int16_t pitch;
    uint8_t gimbal_state;
    uint8_t booster_state;
}Gimbal_t;

// extern struct DR16_t DR16;

/* Read-only diagnostic state: retained until the next actual stop, so idle
 * polling cannot erase the reason a recovery lost its enable. */
typedef enum {
    CHASSIS_STOP_NONE=0, CHASSIS_STOP_COMMAND_TIMEOUT, CHASSIS_STOP_REMOTE_DISABLED,
    CHASSIS_STOP_NOT_READY, CHASSIS_STOP_REARM_REQUIRED, CHASSIS_STOP_FALL,
    CHASSIS_STOP_INVALID_POSE, CHASSIS_STOP_JOINT_NOT_READY
} chassis_stop_reason_t;
/* Stop from a control task; requires an explicit disabled command to rearm. */
void Chassis_Control_Stop(chassis_stop_reason_t reason);
typedef struct {
    uint32_t enable_requests, starts, stops;
    uint32_t last_stop_ms;
    uint8_t last_stop_reason, last_stop_recovery, last_stop_mode;
    /* First unready feedback in each enabled-command episode, including a
     * rejected start. Bit/index i names joint_motor[i]; state 1 is enabled.
     * These do not increment start/stop counters for a rejected idle request. */
    uint32_t last_joint_unready_ms;
    uint8_t last_joint_unready_mask, last_joint_unready_states[4];
} chassis_command_diag_t;
extern volatile chassis_command_diag_t chassis_command_diag;

void DR16_task(void);
void Chassis_Command_Update(void);
void host_ctrl_modefbdata(Host_Ctrl_t *host_ctrl, uint8_t *rx_data,uint32_t data_len);
void host_ctrl_speedfbdata(Host_Ctrl_t *host_ctrl, uint8_t *rx_data,uint32_t data_len);
void Host_Ctrl_RxCallback(uint32_t ID, uint8_t *rx_data,uint32_t data_len);
#endif
