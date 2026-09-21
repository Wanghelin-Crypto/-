#ifndef GIMBAL_BEHAVIOUR_H
#define GIMBAL_BEHAVIOUR_H
#include "struct_typedef.h"
#include "control_config.h"
#include "remote_control.h"
#include <stdio.h>
#include "motor.h"
#include "pid.h"
#include "user_lib.h"

#define GIMBAL_UPPER_LIMIT_PITCH (0.3f)  //弧度值
#define GIMBAL_LOWER_LIMIT_PITCH (-0.5f)

/* RC pitch angles are relative to a measured physical horizontal position.
 * UP_SIGN selects travel limits only; keep the proven feedback polarity.
 */
#define PITCH_RC_LEVEL_RAW_RAD       (0.0f)
#define PITCH_RC_UP_SIGN             (1.0f)
#define PITCH_RC_MAX_UP_RAD          (0.698131701f) /* 40 deg */
#define PITCH_RC_MAX_DOWN_RAD        (0.5f)
#define PITCH_RC_HOME_RATE           (0.698131701f) /* 40 deg/s */
#define PITCH_RC_HOME_APPROACH_KP    (12.0f)
#define PITCH_RC_HOME_SPEED_KI       (3.0f)
#define PITCH_RC_STICK_RATE          (0.9f)         /* 51.6 deg/s */
#define PITCH_RC_STICK_ENTER         (30)
#define PITCH_RC_STICK_EXIT          (18)
#define PITCH_RC_TARGET_ACCEL        (4.5f) /* rad/s^2; release captures position */
#define PITCH_RC_POSITION_KP         (6.0f)
#define PITCH_RC_SPEED_KP            (1.0f) /* Original proven speed-loop gain */
#define PITCH_RC_SPEED_KI            (2.0f) /* Per second, not per task call */
#define PITCH_RC_INTEGRAL_LIMIT      (4.0f)
#define PITCH_RC_SPEED_LIMIT         (1.8f)
#define PITCH_RC_TARGET_LEAD         (0.174532925f)
#define PITCH_RC_GYRO_FILTER_TAU     (0.002f)
#define PITCH_RC_TORQUE_SLEW         (80.0f) /* Bound feedback spikes; N*m/s */
#define PITCH_RC_BRAKE_MS            (100U)
#define PITCH_RC_BRAKE_DAMPING       (1.0f) /* Extra measured-speed damping after release */
#define PITCH_RC_HOME_TOLERANCE      (0.008726646f) /* 0.5 deg */
#define PITCH_RC_HOME_SETTLE_MS      (200U)
/* Level feedforward matches the previous 5*sin(0.2), but remains same-sign
 * throughout the working range. This is an initial estimate, not a load measurement. */
#define PITCH_RC_GRAVITY_LEVEL_TORQUE (0.993346654f)
#define PITCH_RC_SUPPORT_RAMP        (5.0f) /* N*m/s; separate support ramp */
#define PITCH_RC_IMU_SETTLE_MS       (300U)

typedef struct {
    uint8_t active, homing, limited, home_started, stick_active, imu_ready;
    uint8_t home_complete, home_cancelled, home_failed, manual_ready;
    uint32_t ready_ms, activation_count, brake_ms, home_settle_ms, home_elapsed_ms;
    float angle_rad, target_rad, integral_torque, torque;
    float angle_deg, target_deg;
    float target_rate, filtered_speed, support_torque, gravity_torque;
} GimbalPitchRc_t;
extern GimbalPitchRc_t gimbal_pitch_rc;

#define YAW_HOME_RATE          (1.570796327f) /* 90 deg/s */
#define YAW_HOME_ACCEL         (4.188790205f) /* 240 deg/s^2 */
#define YAW_HOME_POSITION_KP   (3.0f)
#define YAW_HOME_SPEED_KI      (2.0f) /* Torque per speed error per second */
#define YAW_HOME_INTEGRAL_LIMIT (1.0f)
#define YAW_HOME_TORQUE_LIMIT  (2.0f)
#define YAW_HOME_TORQUE_SLEW   (10.0f)
#define YAW_HOME_TOLERANCE     (0.017453293f) /* 1 deg */
#define YAW_HOME_SETTLE_SPEED  (0.05f)
#define YAW_HOME_SETTLE_MS     (300U)
#define YAW_HOME_TIMEOUT_MS    (20000U)
typedef struct {
    uint8_t active, complete, failed, manual_ready, handover;
    uint32_t elapsed_ms, settle_ms;
    float error_rad, rate, torque, integral_torque;
} GimbalYawHome_t;
extern GimbalYawHome_t gimbal_yaw_home;
typedef struct {
    uint8_t ready, rounds, failed;
    uint32_t elapsed_ms, last_send_ms;
} GimbalDmArm_t;
extern GimbalDmArm_t gimbal_dm_arm;

#define YAW_HOLD_STICK_ENTER     30
#define YAW_HOLD_STICK_EXIT      18
#define YAW_HOLD_STICK_RATE      (1.8f)
#define YAW_HOLD_POSITION_KP     (4.0f)
#define YAW_HOLD_CORRECT_RATE    (0.8f)
#define YAW_HOLD_ACCEL           (6.0f)
#define YAW_HOLD_SPEED_KI        (2.0f)
#define YAW_HOLD_INTEGRAL_LIMIT  (1.0f)
#define YAW_HOLD_TORQUE_LIMIT    (2.0f)
#define YAW_HOLD_TORQUE_SLEW     (10.0f)
typedef struct {
    uint8_t active, stick_active;
    float angle_rad, target_rad, error_rad, rate, integral_torque, torque;
} GimbalYawHold_t;
extern GimbalYawHold_t gimbal_yaw_hold;

//YAW ANGLE
#define KP_GIMBAL_YAW_ANGLE (20)//150
#define KI_GIMBAL_YAW_ANGLE (0)
#define KD_GIMBAL_YAW_ANGLE (0.05)//70
#define MAX_IOUT_GIMBAL_YAW_ANGLE (0)
#define MAX_OUT_GIMBAL_YAW_ANGLE (8)
//VELOCITY:角速度
#define KP_GIMBAL_YAW_VELOCITY (1)//1200
#define KI_GIMBAL_YAW_VELOCITY (0)
#define KD_GIMBAL_YAW_VELOCITY (0.05)
#define MAX_IOUT_GIMBAL_YAW_VELOCITY (0)
#define MAX_OUT_GIMBAL_YAW_VELOCITY (7)


//YAW ANGLE
#define KP_GIMBAL_YAW_ANGLE_4310 (2)//150
#define KI_GIMBAL_YAW_ANGLE_4310 (0)
#define KD_GIMBAL_YAW_ANGLE_4310 (0.1)//70
#define MAX_IOUT_GIMBAL_YAW_ANGLE_4310 (0)
#define MAX_OUT_GIMBAL_YAW_ANGLE_4310 (3)
//VELOCITY:角速度
#define KP_GIMBAL_YAW_VELOCITY_4310 (1)//1200
#define KI_GIMBAL_YAW_VELOCITY_4310 (0)
#define KD_GIMBAL_YAW_VELOCITY_4310 (0.05)
#define MAX_IOUT_GIMBAL_YAW_VELOCITY_4310 (0)
#define MAX_OUT_GIMBAL_YAW_VELOCITY_4310 (2)


//先单环后串级
//PITCH ANGLE
#define KP_GIMBAL_PITCH_ANGLE (20)     //保证位置响应较快
#define KI_GIMBAL_PITCH_ANGLE (0.1)        
#define KD_GIMBAL_PITCH_ANGLE (0.1)       //  位置稳态，过多可能冲过头
#define MAX_IOUT_GIMBAL_PITCH_ANGLE (2)
#define MAX_OUT_GIMBAL_PITCH_ANGLE (8)  //在速度单环pid下实际可能出现的最大转速
//VELOCITY:角速度
#define KP_GIMBAL_PITCH_VELOCITY (1)         //保证速度响应较快800
#define KI_GIMBAL_PITCH_VELOCITY (0)           
#define KD_GIMBAL_PITCH_VELOCITY (0.1)          
#define MAX_IOUT_GIMBAL_PITCH_VELOCITY (0)   //修正速度静差
#define MAX_OUT_GIMBAL_PITCH_VELOCITY (12)  

// 重力前馈 (gravity feedforward) for pitch axis
#define PITCH_GRAVITY_FF (5.0f)      // 重力补偿系数，上下无力时增大此值
#define PITCH_GRAVITY_OFFSET (0.2f)  // 校准偏移

//电机id
#define GIMBAL_DIRECT_YAW_ID ((uint8_t)0x30)
#define GIMBAL_DIRECT_PITCH_ID ((uint8_t)0x31)

// Motor feedback arbitration IDs (MASTER ID).
#define GIMBAL_DIRECT_YAW_MASTER_ID ((uint16_t)0x20)
#define GIMBAL_DIRECT_PITCH_MASTER_ID ((uint16_t)0x21)

//云台电流发送ID 
#define GIMBAL_CAN_CMD_YAW (1) //CAN1
#define GIMBAL_CAN_CMD_PITCH (1) //CAN1
//#define GIMBAL_STDID_1 (0x1FE)


//电机can口
#define GIMBAL_DIRECT_YAW_CAN ((uint8_t)1)
#define GIMBAL_DIRECT_PITCH_CAN ((uint8_t)1)

//电机种类
#define GIMBAL_DIRECT_YAW_MOTOR_TYPE ((MotorType_e)DM_4310)
#define GIMBAL_DIRECT_PITCH_MOTOR_TYPE ((MotorType_e)DM_4310)

//旋转方向
#define GIMBAL_DIRECT_YAW_DIRECTION (1)
#define GIMBAL_DIRECT_PITCH_DIRECTION (-1)

//减速比
#define GIMBAL_DIRECT_YAW_REDUCTION_RATIO (1)  
#define GIMBAL_DIRECT_PITCH_REDUCTION_RATIO (1)

//电机运行模式
#define GIMBAL_DIRECT_YAW_MODE (0)
#define GIMBAL_DIRECT_PITCH_MODE (0)

//电机角度中值设置
#define GIMBAL_DIRECT_YAW_MID (CONTROL_YAW_ZERO_RAD)    //云台初始化正对齐的时候使用的yaw轴正中心量

//gimbal_init-------------------------------
#define GIMBAL_INIT_TIME (uint32_t)1000

/**
 * @brief 云台模式
 */
typedef enum {
    GIMBAL_ZERO_FORCE=1,  // 云台无力，所有控制量置0
	  GIMBAL_INIT=2,        //云台初始化
    GIMBAL_HAND=3,         // 云台手动控制(IMU反馈)
} GimbalMode_e;
/**
 * @brief 状态、期望和限制值
 */
typedef struct
{
    float pitch;
    float yaw;
	  float yaw_4310;
	  float roll;
} Values_t;
typedef struct
{
    pid_type_def yaw_angle;
    pid_type_def yaw_velocity;  //角速度

    pid_type_def pitch_angle;
    pid_type_def pitch_velocity;
    
} PID_t;
typedef struct
{
    const RC_ctrl_t * rc;  // n遥控器指针
    GimbalMode_e mode,last_mode,mode_before_rc_err;  // 模式

    /*-------------------- Motors --------------------*/
    Motor_s yaw,pitch;
    /*-------------------- Values --------------------*/
    Values_t reference;    // 期望值
    Values_t feedback_pos,feedback_vel;     // 状态值(目前专供给IMU数据)
    Values_t upper_limit;  // 上限值
    Values_t lower_limit;  // 下限值

    PID_t pid;  // PID控制器

    float angle_zero_for_imu; //pitch电机处于中值时imupitch的角度

    uint32_t init_start_time,init_timer;

    bool init_continue; //是否继续进行校准模式
	
	  fp32 Signal_generation;    //信号产生   
	
	  uint32_t last_time;  // (ms)上一次更新时间
    uint32_t duration;   // (ms)任务周期
} Gimbal_s;

typedef struct LPF
{
	LowPassFilter_t GIMBAL_INIT;//云台初始化滤波
} LPF_t;



void GimbalInit(void);
void GimbalSetMode(void);
void GimbalObserver(void);
void GimbalReference(void);
void GimbalConsole(void);
void GimbalSendCmd(void);


#endif


