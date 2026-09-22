#ifndef CONTROL_PORT_H
#define CONTROL_PORT_H
#include "control_bridge.h"
#include "remote_control.h"
#include "can.h"
typedef struct {
    uint16_t limit, heat, cooling, speed_cms;
    uint32_t received_ms, count;
} ControlChassisHeat;
typedef enum {
    CONTROL_HEAT_SOURCE_NONE = 0,
    CONTROL_HEAT_SOURCE_REFEREE = 1,
    CONTROL_HEAT_SOURCE_H7 = 2,
    CONTROL_HEAT_SOURCE_FALLBACK = 3
} ControlHeatSource;
typedef struct {
    uint16_t heat, limit, cooling;
    uint16_t referee_heat, referee_limit, referee_cooling;
    uint16_t h7_heat, h7_limit, h7_cooling;
    uint32_t referee_status_age, referee_heat_age, h7_age, h7_count;
    uint8_t source, power, referee_power, referee_status_seen, referee_heat_seen;
    uint8_t h7_seen, valid;
} ControlHeatDiagnostics;
typedef struct {
    float right_current, left_current, feeder_current;
    float right_speed, left_speed;
    uint32_t updated_ms;
    uint8_t friction;
} ControlShooterOutput;
typedef enum {
    CONTROL_BLOCK_RUN=0, CONTROL_BLOCK_RC_OFFLINE, CONTROL_BLOCK_STOP,
    CONTROL_BLOCK_WAIT_STOP, CONTROL_BLOCK_KEYBOARD_IDLE, CONTROL_BLOCK_IMU_STALE,
    CONTROL_BLOCK_YAW_OFFLINE, CONTROL_BLOCK_PITCH_OFFLINE, CONTROL_BLOCK_DM_DISABLED,
    CONTROL_BLOCK_DM_FAULT, CONTROL_BLOCK_LOOP_GAP, CONTROL_BLOCK_IMU_INVALID,
    CONTROL_BLOCK_IMU_SETTLE, CONTROL_BLOCK_HOMING, CONTROL_BLOCK_HOME_TIMEOUT,
    CONTROL_BLOCK_YAW_HOMING, CONTROL_BLOCK_YAW_HOME_TIMEOUT,
    CONTROL_BLOCK_WAIT_STICK_CENTER, CONTROL_BLOCK_YAW_INVALID,
    CONTROL_BLOCK_DM_ARMING, CONTROL_BLOCK_DM_ARM_TIMEOUT
} ControlBlockReason;
typedef struct {
    uint32_t block_reason, latched_fault, gyro_age_ms, accel_age_ms, loop_ms;
    int16_t ch[4];
    uint8_t rc_online, left_switch, right_switch, source, enabled, stopped_seen;
} ControlDiagnostics;
extern const uint32_t control_firmware_id;
extern volatile ControlDiagnostics control_diagnostics;
extern ControlSelector control_selector;
extern ControlReferee control_referee;
extern ControlTxQueue control_tx;
extern volatile uint32_t control_uart_errors;
extern volatile uint8_t control_gimbal_ready;
extern volatile uint32_t control_imu_gyro_ms, control_imu_accel_ms;
extern volatile uint8_t control_imu_seen;
extern ControlChassisHeat control_chassis_heat;
extern volatile ControlHeatDiagnostics control_heat_diagnostics;
extern volatile int32_t control_feeder_command;
void ControlPortInit(void);
void ControlPortPoll(void);
void ControlPortSend(void);
int ControlImuFresh(void);
void ControlCanReceive(CAN_HandleTypeDef *can,const CAN_RxHeaderTypeDef *h,const uint8_t *data);
void ControlShootRead(ControlCommand *command,uint8_t *ready);
void ControlShootPublish(const ControlShooterOutput *out);
int ControlHeatRead(float *heat,float *limit,float *cooling,uint8_t *power);
int RcSnapshot(RC_ctrl_t *out);
#endif
