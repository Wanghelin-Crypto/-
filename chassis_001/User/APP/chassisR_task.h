#ifndef __CHASSISR_TASK_H
#define __CHASSISR_TASK_H

#include "main.h"
#include "dm8009_drv.h"
#include "rm3508_drv.h"
#include "pid.h"
#include "VMC_calc.h"
#include "INS_task.h"
#include "user_lib.h"
#include "dr16_task.h"

#define chassis_enable (1)           //是否使底盘控制1：使能0：禁用

#define TP_PID_KP 100.0f
#define TP_PID_KI 0.0f 
#define TP_PID_KD 100.0f
#define TP_PID_MAX_OUT  40.0f
#define TP_PID_MAX_IOUT 0.0f

#define TURN_PID_KP 11.0f
#define TURN_PID_KI 0.0f 
#define TURN_PID_KD 2.5f
#define TURN_PID_MAX_OUT  1.0f//轮毂电机的额定扭矩
#define TURN_PID_MAX_IOUT 0.0f

#define ROLL_PID_KP 1400.0f
#define ROLL_PID_KI 0.0f
#define ROLL_PID_KD 70.0f
#define ROLL_PID_MAX_OUT   200.0f
#define ROLL_PID_MAX_IOUT 0.0f

#define LegSwing_PID_KP 40.0f
#define LegSwing_PID_KI 0.0f
#define LegSwing_PID_KD 350.0f
#define LegSwing_PID_MAX_OUT  70.0f
#define LegSwing_PID_MAX_IOUT 0.0f


#define Spin_PID_KP 1.0f           //小陀螺PID
#define Spin_PID_KI 0.0f
#define Spin_PID_KD 0.0f
#define Spin_PID_MAX_OUT  2.5f
#define Spin_PID_MAX_IOUT 0.0f

#define Spin_Steady_PID_KP 0.2f           //小陀螺力补偿PID（用于补偿小陀螺时底盘力矩不对称导致乱晃）
#define Spin_Steady_PID_KI 0.0f
#define Spin_Steady_PID_KD 0.0f
#define Spin_Steady_PID_MAX_OUT  0.7f
#define Spin_Steady_PID_MAX_IOUT 0.0f

#define Speed_PID_KP 2.5f           //行进速度PID
#define Speed_PID_KI 0.0f
#define Speed_PID_KD 0.0f
#define Speed_PID_MAX_OUT  3.3f
#define Speed_PID_MAX_IOUT 0.0f


#define Leg_length (0.19f)  //初始腿长
#define Leg_length_max (0.46f)  //最大腿长
#define Leg_length_min (0.10f)  //最小腿长
#define Leg_length_mid (0.28f)  //缓冲腿长

#define Leg_sbring (0.0f)    //气弹簧力前馈

#define Centrifugal_Force_K (10.0f)

#define chassis_x_offset (0.0f)


#define CHASSIS_BODY_MASS_KG (16.85f)
/* Static vertical load shared by the two legs, in newtons. */
#define Mg (CHASSIS_BODY_MASS_KG * 9.8f * 0.5f)

extern uint8_t mount_step_flag_last;      //上台阶标志位
extern uint8_t cushioning_flag_last;      //电子悬挂标志位

typedef struct
{
  Joint_Motor_t joint_motor[4];
  Wheel_Motor_t wheel_motor[2];
	
	float v_set;//期望速度，单位是m/s
	float target_v;
	float x_set;//期望位置，单位是m
	float turn_set;//期望yaw轴弧度
	float target_turn;
	float leg_set;//期望腿长，单位是m
	float leg_lx_set;
	float target_leg_lx_set;
	float leg_left_set;
	float leg_right_set;
	float last_leg_set;
	float last_leg_left_set;
	float last_leg_right_set;
	float roll_set;
	float roll_target;
	float now_roll_set;

	float v_filter;//滤波后的车体速度，单位是m/s
	float x_filter;//滤波后的车体位置，单位是m
	float v_filter_test;
	float x_filter_test;
	
	float myPithR;
	float myPithGyroR;
	float myPithL;
	float myPithGyroL;
	float roll;
	float total_yaw;
	float theta_err;//两腿夹角误差
	float phi0_err;//两腿夹角误差

	uint8_t spin_flag;//小陀螺标志
		
	float turn_T;//yaw轴补偿
	float leg_tp;//防劈叉补偿
	float Spin_T;//小陀螺力补偿
	float speed_pid_output;//行进速度pid输出
	
	uint8_t start_flag;//启动标志
	uint8_t start_time;//启动倒计时
	uint8_t start_time_flag;//启动倒计时开始标志
	
	uint8_t recover_flag;//一种情况下的倒地自起标志

	uint8_t right_liftoff_flag;
	uint8_t left_liftoff_flag;
	
	uint32_t count_key;
	uint8_t jump_flag;
	float jump_leg;
	uint32_t jump_time_r;
	uint32_t jump_time_l;
	uint8_t jump_status_r;
	uint8_t jump_status_l;

	
} chassis_t;


extern void ChassisR_init(chassis_t *chassis,vmc_leg_t *vmc,PidTypeDef *legr);
extern void ChassisR_task(void);
extern void Pensation_init(PidTypeDef *Tp,PidTypeDef *turn);
extern void LegSwingR_pid_init(PidTypeDef *LegSwing_pid);
extern void Spin_pid_init(PidTypeDef *Spin_pid);
extern void Spin_Steady_pid_init(PidTypeDef *Spin_Steady_pid);
extern void speed_pid_init(PidTypeDef *speed_pid);
uint8_t chassis_recovery_arrived(float actual, float target, float rate, uint16_t *ticks);
void chassis_rollover_target(float measured, float rate, uint8_t direction,
                             float *target, float *goal, uint8_t *phase, uint16_t *ticks);
float chassis_recovery_length_goal(float theta, float target_theta, float body_pitch);
/* Internal normal-balance paired axial controller; caller holds scheduler guard. */
void chassis_support_reset(void);
float chassis_normal_support(chassis_t *chassis, uint8_t side);
float chassis_support_allocate(float base_r, float base_l, float request,
                               float cos_r, float cos_l, float *force_r, float *force_l);
/* Continuous friction compensation; saturation remains at each call site. */
float chassis_wheel_torque_compensate(float torque);
uint8_t chassis_support_liftoff(chassis_t *chassis, vmc_leg_t *vmc, INS_t *ins, uint8_t side);
/* Normal-balance validity envelope: twice the configured motor speed range,
 * after the existing 1/4 joint-angle conversion, plus quantization margin.
 * It is an input guard, not an identified mechanical maximum. */
#define CHASSIS_NORMAL_LEG_RATE_LIMIT (2.0f * 0.25f * V_MAX + 0.1f)
typedef struct {
    uint32_t count, tick_ms;
    float length, angle_rate;
    uint8_t side, nonfinite;
} chassis_pose_guard_t;
extern volatile chassis_pose_guard_t chassis_pose_guard;
uint8_t chassis_pose_check(chassis_t *chassis, const vmc_leg_t *vmc, uint8_t side);
uint8_t chassis_kinematics_update(chassis_t *chassis, vmc_leg_t *vmc,
                                INS_t *ins, float dt, uint8_t side);
float chassis_recovery_support(float theta, float target_theta, float body_pitch, uint8_t swing_phase);
extern uint8_t chassisR_RecoverFromRollover(chassis_t *chassis,vmc_leg_t *vmcr,PidTypeDef *leg,PidTypeDef *LegSwing);
extern void mySaturate(float *in,float min,float max);
extern void chassisR_feedback_update(chassis_t *chassis,vmc_leg_t *vmc,INS_t *ins);
extern void chassisR_control_loop(chassis_t *chassis,vmc_leg_t *vmcr,INS_t *ins,float *LQR_K,PidTypeDef *leg,PidTypeDef *LegSwing);
extern void roll_pid_init(PidTypeDef *roll_pid);
extern void chassisR_DetectFall(void);
void jump_loop_r(chassis_t *chassis,vmc_leg_t *vmcr,PidTypeDef *leg);
#endif


