/**
  *********************************************************************
  * @file      chassisR_task.c/h
  * @brief     该任务控制右半部分的电机，分别是两个DM8009，这三个电机挂载在can1总线上
  * @note       
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */
	
	
#include "chassisR_task.h"
#include "external_imu_uart.h"
#include "chassis_trace.h"
#include "fdcan.h"
#include "cmsis_os.h"

#include "debug_task.h"
#include "SuperCap_task.h"	
#include "Referee.h"
#include "bsp_buzzer.h"


float LQR_K_R[12]={
-13.653328,   -0.784504,   -0.822306,   -1.297234,   12.867212,   1.507143,   35.476105,   2.441715,   4.420272,   6.692735,   38.564331,   2.375040
};


//三次多项式拟合系数
/* M1=16.85 kg, R=0.0675 m; cubic fit over 0.10..0.46 m; simulation/rebuild_lqr.py. */
float Poly_Coefficient[12][4]={
-164.032938,   226.101988,   -121.656516,   2.469878,
2.114513,   0.436407,   -5.668366,   0.263716,
-23.886228,   28.279337,   -11.720351,   0.543548,
-35.128106,   41.774914,   -17.636424,   0.784793,
69.387947,   -22.497591,   -32.338557,   19.301001,
11.381951,   -7.421106,   -1.285069,   1.935778,
831.103831,   -798.715984,   204.267044,   19.545463,
52.525307,   -57.957565,   19.595815,   0.431977,
16.232504,   3.489544,   -16.826533,   7.363392,
24.612602,   4.286976,   -24.582380,   10.992056,
1392.574156,   -1670.325591,   707.354675,   -44.832054,
131.038067,   -162.244537,   71.948815,   -6.306318};


vmc_leg_t right;

extern INS_t INS;
extern vmc_leg_t left;
extern DR16_t DR16;	
extern Host_Ctrl_t host_ctrl;											
chassis_t chassis_move;
															
PidTypeDef LegR_Pid;//右腿的腿长pd
PidTypeDef Tp_Pid;//防劈叉补偿pd
PidTypeDef Turn_Pid;//转向pd
PidTypeDef RollR_Pid;
PidTypeDef LegSwingR_Pid;
PidTypeDef Spin_Pid;
PidTypeDef Spin_Steady_Pid;
PidTypeDef speed_Pid;//行进速度pid

uint32_t CHASSR_TIME=1;
uint8_t Recover_return_flag;
float LegR_Swing_target;
float LegR_length_target;
float LegR_Swing_flag = 0;
uint8_t LegR_Swing_slope_flag = 0;
float LegR_Swing_slope_value = 0;
float LegR_length_slope_value = 0;
uint8_t LegR_Swing_Dir;
uint16_t LegR_waypoint_ticks;
extern uint16_t LegL_waypoint_ticks;
static uint16_t recovery_upright_ticks;
extern uint8_t LegL_Swing_start_flag;
extern float LegL_Swing_flag;
extern uint8_t LegL_Swing_slope_flag;
extern float LegL_Swing_target;
extern float LegL_Swing_slope_value;
extern float LegL_length_slope_value;
extern float LegL_length_target;
float LQR_theta_err;
uint8_t slowstart_flag;
uint8_t slowstart_Angle_flag;
float slowstart_Angle;
uint16_t Step_detection_flag;
uint16_t spin_time;
uint8_t power_save_flag; // 节能模式标志: 0=正常, 1=节能
uint8_t spin_switch;
float follow_angle;
float Spin_speed;
float Spin_speed_K;
extern uint8_t mount_step_flag;      //上台阶
extern uint8_t cushioning_flag;      //电子悬挂
extern SuperCapDataTypeDef SuperCap_Data;
extern Referee_t Referee;
float speed_K;
float speed_max = 2.3f;
// float leg_spin_set;
float power_limit;
float leg_target = Leg_length;
uint8_t step_flag = 0;
uint16_t step_time = 0;
float step_pitch_offset = 0;
float chassis_pitch_offset = -0.02f;



/* A normal-balance pair is calculated from one joint/IMU snapshot. Either
 * leg task may arrive first. Both height PIDs advance exactly once per pair;
 * the second task consumes the already allocated force, not a new PID result.
 * Calls are inside the existing scheduler guard; interrupts stay enabled
 * except for the short sensor snapshot. No CAN transmission is moved. */
extern PidTypeDef LegL_Pid;
typedef struct {
    float base[2], force[2], length[2], theta[2], centrifugal;
    chassis_roll_debug_t roll;
    uint32_t tick_ms, sequence;
    uint8_t consumed, valid, spin;
} chassis_support_pair_t;
chassis_support_pair_t chassis_support_pair;
static uint8_t support_pid_seeded;

void chassis_support_reset(void)
{
    chassis_support_pair.valid = 0u;
    support_pid_seeded = 0u;
}

/* Keep existing height gains and measured-motion damping. Target motion must
 * enter P/I only: differentiating it used to inject up to 106 N in one tick. */
static float support_height_pid(PidTypeDef *pid, float feedback, float target)
{
    float previous = support_pid_seeded ? pid->fdb : feedback;
    PID_Calc(pid, feedback, target);
    pid->Dbuf[0] = previous - feedback;
    pid->Dout = pid->Kd * pid->Dbuf[0];
    pid->out = pid->Pout + pid->Iout + pid->Dout;
    mySaturate(&pid->out, -pid->max_out, pid->max_out);
    return pid->out;
}

static float support_floor(float base, float cosine)
{
    /* Do not add net lift or prevent intentional retraction. A side already
     * below the gate keeps its no-roll baseline as the unloading bound. */
    if (cosine <= 0.0f) return base;
    return fminf(base, (VMC_MIN_VERTICAL_SUPPORT + 0.01f) / cosine);
}

/* Preserve bounded no-roll total. Active roll unloading must not take a side
 * with enough support below the downstream wheel-torque gate. The 0.01 N
 * margin only avoids roundoff at equality; zero correction stays feasible. */
float chassis_support_allocate(float base_r, float base_l, float request,
                               float cos_r, float cos_l,
                               float *force_r, float *force_l)
{
    float lower, upper, u = request;
    mySaturate(&base_r, -260.0f, 260.0f);
    mySaturate(&base_l, -260.0f, 260.0f);
    lower = fmaxf(support_floor(base_l, cos_l) - base_l, base_r - 260.0f);
    upper = fminf(base_r - support_floor(base_r, cos_r), 260.0f - base_l);
    mySaturate(&u, lower, upper);
    *force_r = -(base_r - u);
    *force_l = -(base_l + u);
    return u;
}

float chassis_normal_support(chassis_t *chassis, uint8_t side)
{
    uint32_t now = HAL_GetTick();
    uint8_t bit = (uint8_t)(1u << side);
    uint8_t spin = (chassis_control_mode == 4u);
    chassis_support_pair_t *pair = &chassis_support_pair;
    if (!pair->valid || (pair->consumed & bit) || pair->spin != spin ||
        (uint32_t)(now - pair->tick_ms) >= 3u) {
        vmc_leg_t vr = right, vl = left;
        INS_t pose = {0};
        float pos[4], roll, rate, centrifugal;
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        for (uint8_t i = 0; i < 4u; ++i) pos[i] = chassis->joint_motor[i].para.pos;
        pose.Pitch = INS.Pitch;
        pose.Gyro[0] = INS.Gyro[0];
        roll = INS.Roll;
        rate = INS.Gyro[1];
        centrifugal = INS.Centrifugal;
        __set_PRIMASK(irq);
        /* Same calibrated kinematics as chassis{R,L}_feedback_update. Work
         * on copies so neither leg's velocity history advances twice. */
        vr.phi1 = pi/2.0f - pos[0]*0.25f;
        vr.phi4 = pi/2.0f - pos[1]*0.25f;
        vl.phi1 = pi/2.0f + pos[3]*0.25f;
        vl.phi4 = pi/2.0f + pos[2]*0.25f;
        VMC_calc_1_right(&vr, &pose, 0.003f);
        VMC_calc_1_left(&vl, &pose, 0.003f);
        if (!chassis_pose_check(chassis, &vr, 0u) ||
            !chassis_pose_check(chassis, &vl, 1u)) return 0.0f;
        /* Publish the ramp in the same 3 ms pair that consumes it, rather
         * than waiting for the 10 ms remote-command publisher. */
        chassis->leg_right_set = chassis->leg_left_set = chassis->leg_set;
        pair->length[0] = vr.L0; pair->length[1] = vl.L0;
        pair->theta[0] = vr.theta; pair->theta[1] = vl.theta;
        pair->centrifugal = centrifugal;
        pair->base[0] = Mg/arm_cos_f32(vr.theta)
            + support_height_pid(&LegR_Pid, vr.L0, chassis->leg_right_set) - Leg_sbring
            - centrifugal*Centrifugal_Force_K*spin;
        pair->base[1] = Mg/arm_cos_f32(vl.theta)
            + support_height_pid(&LegL_Pid, vl.L0, chassis->leg_left_set) - Leg_sbring
            + centrifugal*Centrifugal_Force_K*spin;
        support_pid_seeded = 1u;
        pair->roll.angle = roll;
        pair->roll.rate = rate;
        pair->roll.request = RollR_Pid.Kp*(chassis->roll_set + 0.012f - roll)
                           - RollR_Pid.Kd*rate;
        pair->roll.applied = chassis_support_allocate(pair->base[0], pair->base[1],
            pair->roll.request, arm_cos_f32(vr.theta), arm_cos_f32(vl.theta),
            &pair->force[0], &pair->force[1]);
        pair->roll.tick_ms = pair->tick_ms = now;
        pair->consumed = 0u;
        pair->spin = spin;
        ++pair->sequence;
        pair->valid = 1u;
    }
    pair->consumed |= bit;
    chassis_roll_debug = pair->roll;
    chassis->now_roll_set = pair->roll.applied;
    return pair->force[side];
}

uint8_t chassis_support_liftoff(chassis_t *chassis, vmc_leg_t *vmc,
                              INS_t *ins, uint8_t side)
{
    chassis_support_pair_t *pair = &chassis_support_pair;
    if (chassis->start_flag && !chassis->recover_flag &&
        !chassis->jump_flag && !step_flag && pair->valid &&
        (pair->consumed & (1u << side))) {
        /* This is a requested-force gate, not measured contact. Project the
         * allocated force using the SAME pose as its budget calculation. */
        vmc->FN = -pair->force[side] * arm_cos_f32(pair->theta[side]);
        return vmc->FN < VMC_MIN_VERTICAL_SUPPORT;
    }
    return side ? ground_detectionL(vmc, ins) : ground_detectionR(vmc, ins);
}


volatile chassis_pose_guard_t chassis_pose_guard;

uint8_t chassis_pose_check(chassis_t *chassis, const vmc_leg_t *vmc, uint8_t side)
{
    uint8_t nonfinite = !isfinite(vmc->L0) || !isfinite(vmc->theta) ||
        !isfinite(vmc->d_phi0) || !isfinite(vmc->d_theta) ||
        !isfinite(vmc->d_L0) || vmc->L0 <= 0.0f;
    uint8_t discontinuity = chassis->start_flag && !chassis->recover_flag &&
        !chassis->jump_flag && !step_flag &&
        fabsf(vmc->d_phi0) > CHASSIS_NORMAL_LEG_RATE_LIMIT;
    if (!nonfinite && !discontinuity) return 1u;
    if (chassis->start_flag) {
        ++chassis_pose_guard.count;
        chassis_pose_guard.tick_ms = HAL_GetTick();
        chassis_pose_guard.length = vmc->L0;
        chassis_pose_guard.angle_rate = vmc->d_phi0;
        chassis_pose_guard.side = side;
        chassis_pose_guard.nonfinite = nonfinite;
        Chassis_Control_Stop(CHASSIS_STOP_INVALID_POSE);
    }
    chassis_support_reset();
    chassis->wheel_motor[0].wheel_T = chassis->wheel_motor[1].wheel_T = 0.0f;
    right.F0 = right.Tp = left.F0 = left.Tp = 0.0f;
    right.torque_set[0] = right.torque_set[1] = 0.0f;
    left.torque_set[0] = left.torque_set[1] = 0.0f;
    return 0u;
}

uint8_t chassis_kinematics_update(chassis_t *chassis, vmc_leg_t *vmc,
                                INS_t *ins, float dt, uint8_t side)
{
    vmc_leg_t next = *vmc;
    if (side) VMC_calc_1_left(&next, ins, dt);
    else VMC_calc_1_right(&next, ins, dt);
    /* Validate before committing derivative history or calculating LQR. */
    if (!chassis_pose_check(chassis, &next, side)) return 0u;
    *vmc = next;
    return 1u;
}

void ChassisR_task(void)
{
	while(INS.ins_flag==0)
	{//等待加速度收敛
	  osDelay(1);
	}

	ChassisR_init(&chassis_move,&right,&LegR_Pid);//初始化右边两个关节电机和右边轮毂电机的id和控制模式、初始化腿部
	Pensation_init(&Tp_Pid,&Turn_Pid);//补偿pid初始化
	roll_pid_init(&RollR_Pid);
	LegSwingR_pid_init(&LegSwingR_Pid);
	Spin_pid_init(&Spin_Pid);
	Spin_Steady_pid_init(&Spin_Steady_Pid);
	speed_pid_init(&speed_Pid);

	while(1)
	{
		chassisR_feedback_update(&chassis_move,&right,&INS);//更新数据
		
	  	chassisR_control_loop(&chassis_move,&right,&INS,LQR_K_R,&LegR_Pid,&LegSwingR_Pid);//控制计算
   
		chassisR_DetectFall();

#if EXTERNAL_IMU_ENABLED
		if (!INS.ins_flag || !ExternalIMU_UART_IsHealthy())
			chassis_move.start_flag = 0;
#endif
		if(chassis_enable){
			if(chassis_move.start_flag==1
#if EXTERNAL_IMU_ENABLED
				&& INS.ins_flag && ExternalIMU_UART_IsHealthy()
#endif
			)
			{
				mit_ctrl(&hfdcan1,chassis_move.joint_motor[1].para.id, 0.0f, 0.0f,0.0f, 0.0f,right.torque_set[0]);//right.torque_set[1]
				osDelay(CHASSR_TIME);
				mit_ctrl(&hfdcan1,chassis_move.joint_motor[0].para.id, 0.0f, 0.0f,0.0f, 0.0f,right.torque_set[1]);//right.torque_set[0]
				osDelay(CHASSR_TIME);
				rm3508_settorque(&hfdcan1,1, -chassis_move.wheel_motor[0].wheel_T);//右边轮毂电机
				osDelay(CHASSR_TIME);
			}
			else
			{
				mit_ctrl(&hfdcan1,chassis_move.joint_motor[1].para.id, 0.0f, 0.0f,0.0f, 0.0f,0.0f);//right.torque_set[1]
				osDelay(CHASSR_TIME);
				mit_ctrl(&hfdcan1,chassis_move.joint_motor[0].para.id, 0.0f, 0.0f,0.0f, 0.0f,0.0f);//right.torque_set[0]
				osDelay(CHASSR_TIME);
				rm3508_settorque(&hfdcan1,1,0.0f);//右边轮毂电机
				osDelay(CHASSR_TIME);
			}
		}
		else{
			mit_ctrl(&hfdcan1,chassis_move.joint_motor[1].para.id, 0.0f, 0.0f,0.0f, 0.0f,0.0f);//right.torque_set[1]
			osDelay(CHASSR_TIME);
			mit_ctrl(&hfdcan1,chassis_move.joint_motor[0].para.id, 0.0f, 0.0f,0.0f, 0.0f,0.0f);//right.torque_set[0]
			osDelay(CHASSR_TIME);
			rm3508_settorque(&hfdcan1,1,0.0f);//右边轮毂电机
			osDelay(CHASSR_TIME);
		}
		
	}
}

void ChassisR_init(chassis_t *chassis,vmc_leg_t *vmc,PidTypeDef *legr)
{
  const static float legr_pid[3] = {LEG_PID_KP, LEG_PID_KI,LEG_PID_KD};

	joint_motor_init(&chassis->joint_motor[0],6,MIT_MODE);//发送id为6
	joint_motor_init(&chassis->joint_motor[1],8,MIT_MODE);//发送id为8
	
	VMC_init(vmc);//给杆长赋值
	
	PID_init(legr, PID_POSITION,legr_pid, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT);//腿长pid

	for(int j=0;j<10;j++)
	{
	  eliminate_error_motor_mode(&hfdcan1,chassis->joint_motor[1].para.id,chassis->joint_motor[1].mode);
	  osDelay(1);
	}
	for(int j=0;j<10;j++)
	{
	  eliminate_error_motor_mode(&hfdcan1,chassis->joint_motor[0].para.id,chassis->joint_motor[0].mode);
	  osDelay(1);
	}
	
	for(int j=0;j<10;j++)
	{
	  enable_motor_mode(&hfdcan1,chassis->joint_motor[1].para.id,chassis->joint_motor[1].mode);
	  osDelay(1);
	}
	for(int j=0;j<10;j++)
	{
	  enable_motor_mode(&hfdcan1,chassis->joint_motor[0].para.id,chassis->joint_motor[0].mode);
	  osDelay(1);
	}
}

void Pensation_init(PidTypeDef *Tp,PidTypeDef *turn)
{//补偿pid初始化：防劈叉补偿、偏航角补偿

	const static float tp_pid[3] = {TP_PID_KP, TP_PID_KI, TP_PID_KD};
	const static float turn_pid[3] = {TURN_PID_KP, TURN_PID_KI, TURN_PID_KD};
	
	PID_init(Tp, PID_POSITION, tp_pid, TP_PID_MAX_OUT,TP_PID_MAX_IOUT);
	PID_init(turn, PID_POSITION, turn_pid, TURN_PID_MAX_OUT, TURN_PID_MAX_IOUT);

}

void roll_pid_init(PidTypeDef *roll_pid)
{
	const static float roll[3] = {ROLL_PID_KP, ROLL_PID_KI, ROLL_PID_KD};
	
	PID_init(roll_pid, PID_POSITION, roll, ROLL_PID_MAX_OUT,ROLL_PID_MAX_IOUT);
}

void LegSwingR_pid_init(PidTypeDef *LegSwing_pid)
{
	const static float LegSwing[3] = {LegSwing_PID_KP, LegSwing_PID_KI, LegSwing_PID_KD};
	
	PID_init(LegSwing_pid, PID_POSITION, LegSwing, LegSwing_PID_MAX_OUT,LegSwing_PID_MAX_IOUT);
}

void Spin_pid_init(PidTypeDef *Spin_pid)
{
	const static float Spin[3] = {Spin_PID_KP, Spin_PID_KI, Spin_PID_KD};
	
	PID_init(Spin_pid, PID_POSITION, Spin, Spin_PID_MAX_OUT,Spin_PID_MAX_IOUT);
}

void Spin_Steady_pid_init(PidTypeDef *Spin_Steady_pid)
{
	const static float Spin_Steady[3] = {Spin_Steady_PID_KP, Spin_Steady_PID_KI, Spin_Steady_PID_KD};
	
	PID_init(Spin_Steady_pid, PID_POSITION, Spin_Steady, Spin_Steady_PID_MAX_OUT,Spin_Steady_PID_MAX_IOUT);
}

void speed_pid_init(PidTypeDef *speed_pid)
{
	const static float speed[3] = {Speed_PID_KP, Speed_PID_KI, Speed_PID_KD};
	
	PID_init(speed_pid, PID_POSITION, speed, Speed_PID_MAX_OUT,Speed_PID_MAX_IOUT);
}



void chassisR_feedback_update(chassis_t *chassis,vmc_leg_t *vmc,INS_t *ins)
{
  	vmc->phi1=pi/2.0f-chassis->joint_motor[0].para.pos * 0.25f;
	vmc->phi4=pi/2.0f-chassis->joint_motor[1].para.pos * 0.25f;
	
	chassis->myPithR=ins->FilterPitch;
	// chassis->myPithGyroR=ins->Gyro[0];
	chassis->myPithGyroR=ins->FilterPitchGyro;
	
	chassis->total_yaw=ins->YawTotalAngle;
	chassis->roll=ins->Roll;
	chassis->theta_err=0.0f-(vmc->theta-left.theta);
	chassis->phi0_err=0.0f-((vmc->phi0+ pi)-(left.phi0 + pi));

	if(chassis->phi0_err > pi)
	{
		chassis->phi0_err=chassis->phi0_err-2.0f*pi;
	}
	else if(chassis->phi0_err < -pi)
	{
		chassis->phi0_err=chassis->phi0_err+2.0f*pi;
	}

	LQR_theta_err = -0.2356f * (vmc->L0+left.L0)*0.5f + 0.098173f;
}

/* Add weight support only during the final, upright part of self-start.
 * Keep it out of the large-angle swing/rollover path. The angle gates also
 * keep cos(theta) away from zero. Invalid angles produce no added force.
 */
float chassis_recovery_support(float theta, float target_theta, float body_pitch, uint8_t swing_phase)
{
    float angle = fabsf(theta);
    float target_angle = fabsf(target_theta);
    float pitch = fabsf(body_pitch);
    float leg_blend;
    float pitch_blend;

    if (swing_phase != 2u || !(angle < 0.6f) || !(target_angle < 0.6f) || !(pitch < 0.6f))
        return 0.0f;

    if (target_angle > angle) angle = target_angle;
    /* Full support inside the existing 0.5 rad recovery handoff window. */
    leg_blend = (angle <= 0.5f) ? 1.0f : (0.6f - angle) / 0.1f;
    pitch_blend = (pitch <= 0.3f) ? 1.0f : (0.6f - pitch) / 0.3f;
    return Mg * leg_blend * pitch_blend / arm_cos_f32(theta);
}

/* Restore the earlier low-pose capture sequence: the software angle moves
 * monotonically toward zero, then retracts to the 0.10 m capture command.
 * Measured sway must not send the leg back to the 0.46 m swing target.
 * The normal leg ramp raises to 0.19 m only after wheel balance is active. */
float chassis_recovery_length_goal(float theta, float target_theta, float body_pitch)
{
    float target = angle_wrap(target_theta, 2.0f*pi);
    if (!isfinite(theta) || !isfinite(target) || !isfinite(body_pitch)) return Leg_length_min;
    return target > 0.5f && target < pi*0.8f ? Leg_length_max : Leg_length_min;
}

/* Waypoints finish from measured motion, not just the software ramp.
 * 30 samples at 3 ms = 90 ms; limits are completion gates, not PID gains. */
uint8_t chassis_recovery_arrived(float actual, float target, float rate, uint16_t *ticks)
{
    if (fabsf(angle_wrap(target - actual, 2.0f*pi)) < 0.12f && fabsf(rate) < 0.8f) {
        if (*ticks < 30u) ++*ticks;
    } else *ticks = 0;
    return *ticks >= 30u;
}

/* Preserve the original rollover direction and branch-cut waypoints. */
void chassis_rollover_target(float measured, float rate, uint8_t direction,
                             float *target, float *goal, uint8_t *phase, uint16_t *ticks)
{
    if (*phase == 0u) {
        if ((direction && *target >= -pi/2.0f) || (!direction && *target <= -pi/2.0f)) {
            *goal = -pi/2.0f;
            *phase = 2u;
        } else {
            *goal = direction ? -pi : pi;
            *phase = 1u;
        }
    }
    if (*target == *goal) chassis_recovery_arrived(measured, *goal, rate, ticks);
    else *ticks = 0;
    if (*phase == 1u && *ticks >= 30u) {
        *target = direction ? pi : -pi;
        *goal = -pi/2.0f;
        *phase = 2u;
        *ticks = 0;
    }
    if (*phase == 3u) *goal = direction ? -pi : 0.0f;
    slope_following(goal, target, 0.006f);
}

uint8_t chassisR_RecoverFromRollover(chassis_t *chassis,vmc_leg_t *vmcr,PidTypeDef *leg,PidTypeDef *LegSwing)
{
    chassis_support_reset();
    if (!chassis->start_flag) {
        LegR_Swing_flag = 0;
        LegR_Swing_slope_flag = 0;
        LegR_waypoint_ticks = 0;
        recovery_upright_ticks = 0;
        vmcr->Tp = vmcr->F0 = 0.0f;
        chassis->wheel_motor[0].wheel_T = 0.0f;
        return 0;
    }
    if (chassis->recover_flag == 2u) {
        if (LegR_Swing_flag == 0) {
            LegR_Swing_target = angle_wrap(vmcr->phi0, 2.0f*pi);
            LegR_length_target = vmcr->L0;
            LegR_Swing_Dir = chassis->myPithR > 0.0f;
            LegR_Swing_slope_flag = 0;
            LegR_waypoint_ticks = 0;
            PID_clear(leg); PID_clear(LegSwing);
            LegR_Swing_flag = 1;
            recovery_upright_ticks = 0;
        }
        chassis_rollover_target(vmcr->phi0, vmcr->d_phi0, LegR_Swing_Dir,
                                &LegR_Swing_target, &LegR_Swing_slope_value,
                                &LegR_Swing_slope_flag, &LegR_waypoint_ticks);
        if (LegR_Swing_slope_flag == 2u && LegL_Swing_slope_flag == 2u &&
            LegR_waypoint_ticks >= 30u && LegL_waypoint_ticks >= 30u) {
            LegR_Swing_slope_flag = LegL_Swing_slope_flag = 3u;
            LegR_waypoint_ticks = LegL_waypoint_ticks = 0;
        }
        LegR_length_slope_value = LegR_Swing_slope_flag <= 1u ? Leg_length_min : Leg_length_max;
        vmcr->Tp = -PID_Calc_Ring(LegSwing,vmcr->phi0,LegR_Swing_target,2.0f*pi);
        slope_following(&LegR_length_slope_value,&LegR_length_target,0.0035f);
        vmcr->F0 = -(PID_Calc(leg,vmcr->L0,LegR_length_target) - Leg_sbring);
        chassis->wheel_motor[0].wheel_T = 0.0f;
        /* A brief crossing of horizontal is not a completed rollover. */
        if (fabsf(chassis->myPithR) < 0.3f && fabsf(chassis->myPithGyroR) < 0.5f) {
            if (recovery_upright_ticks < 40u) ++recovery_upright_ticks;
        } else recovery_upright_ticks = 0;
        if (recovery_upright_ticks >= 40u) {
            LegR_Swing_flag = LegL_Swing_flag = 0;
            LegR_Swing_slope_flag = LegL_Swing_slope_flag = 0;
            LegR_waypoint_ticks = LegL_waypoint_ticks = 0;
            LegL_Swing_start_flag = 1;
            chassis->v_set = 0.0f;
            chassis->x_filter = chassis->x_set = 0.0f;
            chassis->turn_set = chassis->total_yaw;
            chassis->recover_flag = 1;
        }
        return 1;
    }
    if (chassis->recover_flag == 1u) {
        if (LegR_Swing_flag == 0) {
            LegR_Swing_target = angle_wrap(vmcr->theta, 2.0f*pi);
            LegR_length_target = vmcr->L0;
            PID_clear(leg); PID_clear(LegSwing);
            LegR_Swing_flag = 1;
        }
        /* Upright self-start takes the shortest arc to zero on either side. */
        LegR_Swing_slope_flag = 2;
        LegR_Swing_slope_value = 0.0f;
        LegL_Swing_start_flag = 1;
        angle_slope_following(0.0f, &LegR_Swing_target, 0.012f);
        LegR_length_slope_value = chassis_recovery_length_goal(vmcr->theta, LegR_Swing_target, chassis->myPithR);
        vmcr->Tp = PID_Calc_Ring(LegSwing,vmcr->theta,LegR_Swing_target,2.0f*pi);
        /* Existing recovery ramp to low capture; normal rise follows under LQR. */
        slope_following(&LegR_length_slope_value,&LegR_length_target,0.004f);
        vmcr->F0 = -(PID_Calc(leg,vmcr->L0,LegR_length_target) - Leg_sbring
            + chassis_recovery_support(angle_wrap(vmcr->theta,2.0f*pi), LegR_Swing_target,
                                       chassis->myPithR, LegR_Swing_slope_flag));
        chassis->wheel_motor[0].wheel_T = 0.0f;
        /* Balance must catch a moving inverted pendulum. Requiring 90 ms of
         * near-zero rates with both wheels disabled can trap this phase forever.
         * Restore the earlier angle/low-height-command capture window; retain
         * the stricter measured dwell for actual rollover waypoints above. */
        if (fabsf(angle_wrap(vmcr->theta,2.0f*pi)) < 0.5f &&
            fabsf(angle_wrap(left.theta,2.0f*pi)) < 0.5f &&
            fabsf(LegR_Swing_target) < 0.5f && fabsf(LegL_Swing_target) < 0.5f &&
            LegL_Swing_slope_flag == 2u &&
            LegR_length_target == Leg_length_min && LegL_length_target == Leg_length_min &&
            fabsf(chassis->myPithR) < 0.3f &&
            isfinite(vmcr->L0) && isfinite(left.L0) &&
            vmcr->L0 > 0.0f && left.L0 > 0.0f) {
            uint32_t irq_mask = __get_PRIMASK();
            __disable_irq();
            LegL_Swing_start_flag = 0;
            LegR_Swing_flag = LegL_Swing_flag = 0;
            LegR_Swing_slope_flag = LegL_Swing_slope_flag = 0;
            chassis->v_set = 0.0f;
            chassis->x_filter = chassis->x_set = 0.0f;
            chassis->turn_set = chassis->total_yaw;
            /* The low capture command is not the measured capture height.
             * Seeding normal balance at 0.10 m while the legs are still near
             * 0.14 m cancels gravity support through the height P term.
             * Start the shared normal-height ramp at the measured mean;
             * retain the existing capture window and immediate wheel catch. */
            chassis->leg_set = 0.5f*(vmcr->L0 + left.L0);
            mySaturate(&chassis->leg_set, Leg_length_min, Leg_length_max);
            chassis->leg_left_set = chassis->leg_right_set = chassis->leg_set;
            leg_target = Leg_length;
            chassis->recover_flag = 0;
            __set_PRIMASK(irq_mask);
        }
        return 1;
    }
    vmcr->Tp = vmcr->F0 = 0.0f;
    chassis->wheel_motor[0].wheel_T = 0.0f;
    return 0;
}

void chassisR_DetectFall(void)
{
	if(chassis_move.recover_flag==0)
	{
		if(chassis_move.myPithR > 0.6f || chassis_move.myPithR < -0.6f)
		{
			chassis_move.start_flag=0;
		}
	}
}

uint8_t half_spin_flag = 0;

//功率控制
void chassis_power_limit(void)
{
        /* Missing referee data: use the original low spin speed (6 rad/s).
         * Calculate every cycle so a cold low-energy branch cannot retain zero. */
        Spin_speed_K = Referee.RobotStatus.Chassis_Power_Limit >= 1u
                     ? Referee.RobotStatus.Chassis_Power_Limit / 60.0f : 6.0f/11.0f;
        mySaturate(&Spin_speed_K, 0.0f, 1.0f);
		// 滞回节能控制: 电量低于下限进入节能, 充回上限以上恢复
		if(SuperCap_Data.energy < 30.0f){
			power_save_flag = 1;
			spin_time = 0;
		}
		else if(SuperCap_Data.energy > 80.0f){
			power_save_flag = 0;
		}

		if(power_save_flag == 0)
		{
			speed_K = Referee.RobotStatus.Chassis_Power_Limit/70.0f * speed_max;
			if(speed_K > speed_max){speed_K = speed_max;}


			if(fabs(chassis_move.v_set) > 0.01){
				Spin_speed = 8.0f * Spin_speed_K;
			}
			else if(chassis_move.leg_set> Leg_length_mid + 0.01f){
				Spin_speed = 11.0f * Spin_speed_K;
			}
			else{
                if (++spin_time > 150u) {
                    spin_time = 0;
                    spin_switch = !spin_switch;
                }
                Spin_speed = (spin_switch ? 6.0f : 11.0f) * Spin_speed_K;
			}
		}
		else{
			
			if(fabs(chassis_move.v_set) > 0.01){
				Spin_speed = 8.0f * Spin_speed_K;
			}
			else{
				Spin_speed = 11.0f * Spin_speed_K;
			}
			speed_K = Referee.RobotStatus.Chassis_Power_Limit/70.0f * speed_max * 0.9f;
		}

	if(SuperCap_Data.power > Referee.RobotStatus.Chassis_Power_Limit - 10.0f){
		power_limit = 1 - (SuperCap_Data.power - (Referee.RobotStatus.Chassis_Power_Limit - 10.0f)) / 200.0f;
	}
	else{power_limit = 1.0f;}

	if(SuperCap_Data.energy < 60.0f){
		power_limit = power_limit * ((float)SuperCap_Data.energy+60.0f) / 100.0f;
	}
	if(power_limit < 0.6f){power_limit = 0.6f;}

	if((fabs(chassis_move.leg_set - Leg_length_mid) < 0.01f && chassis_move.spin_flag == 0) || Referee.RobotStatus.Chassis_Power_Limit < 1.0f)
	{
		speed_K = speed_max;
	}
}

float chassis_wheel_torque_compensate(float torque)
{
    if (!isfinite(torque)) return 0.0f;
    float magnitude = fabsf(torque);
    /* The previous +/-0.3 step at |T|=0.3 repeatedly kicked the wheels
     * during small balance corrections. Ramp the same maximum compensation
     * over 0.3..0.6 instead; low-torque feedback gains remain unchanged. */
    if (magnitude <= 0.3f) return torque;
    float compensation = fminf(magnitude - 0.3f, 0.3f);
    return torque + (torque > 0.0f ? compensation : -compensation);
}

void chassisR_control_loop(chassis_t *chassis,vmc_leg_t *vmcr,INS_t *ins,float *LQR_K,PidTypeDef *leg,PidTypeDef *LegSwing)
{
    chassis_trace_sample_t trace;
    volatile chassis_trace_ring_t *trace_ring = chassis_trace_begin(
        CHASSIS_TRACE_RIGHT, chassis->start_flag, HAL_GetTick(), &trace);
	/* Publish a heartbeat before pose validation can return early. */
	lqr_right_tick_ms = HAL_GetTick();
	lqr_right_active = 0u;

	if (!chassis_kinematics_update(chassis,vmcr,ins,((float)CHASSR_TIME)*3.0f/1000.0f,0u)) return;
	for(int i=0;i<12;i++){
		LQR_K[i]=LQR_K_calc(&Poly_Coefficient[i][0],(vmcr->L0 + left.L0)*0.5f);  
	}

	chassis_power_limit();

	static float Spin_target;
	if(chassis_move.leg_set > 0.2f){
		Spin_target = Spin_speed * (1 - (chassis_move.leg_set-0.2f) * 0.8f);
	}
	else{
		Spin_target = Spin_speed;
	}

    static uint8_t previous_mode, previous_motion;
    if (!chassis->start_flag || chassis->recover_flag) {
        previous_mode = previous_motion = 0;
        chassis->turn_set = chassis->total_yaw;
    }
	//yaw轴pid计算
	switch (chassis_control_mode){
	case 1:
		chassis->turn_T=Turn_Pid.Kp*(chassis->turn_set-chassis->total_yaw)-Turn_Pid.Kd*ins->Gyro[2];
		slowstart_flag = 0;
		slowstart_Angle_flag = 0;
		half_spin_flag = 0;
		chassis_move.spin_flag = 0;
		break;
	case 2:
		chassis->turn_T=Turn_Pid.Kp*(chassis->turn_set-chassis->total_yaw)-Turn_Pid.Kd*ins->Gyro[2];
		slowstart_flag = 0;
		slowstart_Angle_flag = 0;
		half_spin_flag = 0;
		chassis_move.spin_flag = 0;
		break;
    case 3:
        if (chassis_motion_active) {
            chassis->turn_T=Turn_Pid.Kp*chassis_motion_heading-Turn_Pid.Kd*ins->Gyro[2];
            chassis->turn_set=chassis->total_yaw;
        } else {
            /* Refresh a stale heading reference when stationary mode 3 is
             * entered or the stored error is clearly invalid. Keep normal
             * small-error heading hold active while standing. */
            if (previous_mode != 3u || previous_motion ||
                fabsf(angle_wrap(chassis->turn_set - chassis->total_yaw,
                                 2.0f*pi)) > 0.5f) {
                chassis->turn_set=chassis->total_yaw;
            }
            chassis->turn_T=Turn_Pid.Kp*angle_wrap(chassis->turn_set-chassis->total_yaw,2.0f*pi)
                           -Turn_Pid.Kd*ins->Gyro[2];
        }
        slowstart_flag=1;
        slowstart_Angle_flag=0;
        half_spin_flag=0;
        chassis_move.spin_flag=0;
        break;
	case 4:
		chassis->turn_T=PID_Calc(&Spin_Pid,ins->Gyro[2],Spin_target);
		chassis->turn_set = chassis->total_yaw;
		slowstart_flag = 0;
		slowstart_Angle_flag = 0;
		half_spin_flag = 0;
		chassis_move.spin_flag = 1;
		break;
	default:
		chassis->turn_T=0.0f;
		chassis_move.spin_flag=0;
		slowstart_flag=0;
		slowstart_Angle_flag=0;
		half_spin_flag=0;
		break;
	}
    /* The self-start/leg-length ramp can move the body before neutral mode 3
     * becomes stationary. Do not turn that startup displacement into a large
     * position-hold correction on the first balance cycle. */
    if (chassis_control_mode == 3u && !chassis_motion_active &&
        (previous_mode != 3u || previous_motion)) {
        chassis->x_filter = chassis->x_set = 0.0f;
    }
    previous_mode = chassis_control_mode;
    previous_motion = chassis_motion_active;
    /* The direct heading PD bypasses PID_Calc, so apply its configured limit
     * here. A 90-degree steering request must not consume all wheel torque. */
    if (chassis_control_mode >= 1u && chassis_control_mode <= 3u)
        mySaturate(&chassis->turn_T, -Turn_Pid.max_out, Turn_Pid.max_out);
	chassis->leg_tp=PID_Calc(&Tp_Pid, -chassis->phi0_err,0.0f);//防劈叉pid计算
	if(fabs(chassis_move.v_set) < 0.01f && (chassis_control_mode == 4 || (chassis_control_mode == 3 && slowstart_flag == 0)))
	{
		chassis->Spin_T=PID_Calc(&Spin_Steady_Pid,chassis_move.wheel_motor[0].wheel_T-chassis_move.wheel_motor[1].wheel_T,0.0f);
	}
	else
	{
		chassis->Spin_T=0.0f;
	}

	//行进速度pid计算
	chassis->speed_pid_output = PID_Calc(&speed_Pid,chassis->v_filter,chassis->v_set);
	if(fabs(chassis->v_set) > 0.001f)
	{
		if(chassis->speed_pid_output > Speed_PID_MAX_OUT * 0.65f){chassis->speed_pid_output = Speed_PID_MAX_OUT * 0.65f;}
		else if(chassis->speed_pid_output < -Speed_PID_MAX_OUT * 0.65f){chassis->speed_pid_output = -Speed_PID_MAX_OUT * 0.65f;}
	}
	else
	{
		if(chassis->speed_pid_output > Speed_PID_MAX_OUT * 0.9f){chassis->speed_pid_output = Speed_PID_MAX_OUT * 0.9f;}
	}

	if(chassis->leg_set > Leg_length_max-0.08f && chassis_control_mode == 3 && slowstart_flag == 1){
		chassis_pitch_offset = -0.2f;
	}
	else{
		chassis_pitch_offset = -0.02f;
	}
	

    if (trace_ring) {
        trace.length = vmcr->L0;
        trace.length_rate = vmcr->d_L0;
        trace.theta = vmcr->theta;
        trace.theta_rate = vmcr->d_theta;
        trace.pitch_raw = ins->Pitch;
        trace.pitch_used = chassis->myPithR;
        trace.gyro_raw = ins->Gyro[0];
        trace.gyro_used = chassis->myPithGyroR;
        trace.velocity = chassis->v_filter;
        trace.velocity_target = chassis->v_set;
        trace.position = chassis->x_filter;
        trace.position_target = chassis->x_set;
        trace.speed_pid = chassis->speed_pid_output;
    }
	lqr_right_wheel_theta = -LQR_K[0]*(angle_wrap(vmcr->theta,2.0f*pi)+LQR_theta_err);
	lqr_right_wheel_theta_rate = -LQR_K[1]*vmcr->d_theta;
	lqr_right_wheel_position = -LQR_K[2]*(-(chassis->x_filter + chassis_x_offset))*power_limit;
	lqr_right_wheel_speed_pid = -LQR_K[3]*chassis->speed_pid_output*power_limit;
	lqr_right_wheel_pitch = -LQR_K[4]*(-chassis->myPithR-chassis_pitch_offset);
	lqr_right_wheel_pitch_rate = -LQR_K[5]*(-chassis->myPithGyroR);
	lqr_right_wheel_sum = lqr_right_wheel_theta + lqr_right_wheel_theta_rate
		+ lqr_right_wheel_position + lqr_right_wheel_speed_pid
		+ lqr_right_wheel_pitch + lqr_right_wheel_pitch_rate;
	lqr_right_hip_theta = -LQR_K[6]*(angle_wrap(vmcr->theta,2.0f*pi)+LQR_theta_err);
	lqr_right_hip_theta_rate = -LQR_K[7]*vmcr->d_theta;
	lqr_right_hip_position = -LQR_K[8]*(-(chassis->x_filter + chassis_x_offset))*power_limit;
	lqr_right_hip_speed_pid = -LQR_K[9]*chassis->speed_pid_output*power_limit;
	lqr_right_hip_pitch = -LQR_K[10]*(-chassis->myPithR-chassis_pitch_offset);
	lqr_right_hip_pitch_rate = -LQR_K[11]*(-chassis->myPithGyroR);
	lqr_right_hip_sum = lqr_right_hip_theta + lqr_right_hip_theta_rate
		+ lqr_right_hip_position + lqr_right_hip_speed_pid
		+ lqr_right_hip_pitch + lqr_right_hip_pitch_rate;
	chassis->wheel_motor[0].wheel_T=-(LQR_K[0]*(angle_wrap(vmcr->theta,2.0f*pi)+LQR_theta_err)
									+LQR_K[1]*(vmcr->d_theta-0.0f)
									+LQR_K[2]*(-(chassis->x_filter + chassis_x_offset)-0.0f)*power_limit
									+LQR_K[3]*(chassis->speed_pid_output)*power_limit
									+LQR_K[4]*(-chassis->myPithR-chassis_pitch_offset)
									+LQR_K[5]*(-chassis->myPithGyroR-0.0f));

	//右边髋关节输出力矩
	vmcr->Tp=-(LQR_K[6]*(angle_wrap(vmcr->theta,2.0f*pi)+LQR_theta_err)
				+LQR_K[7]*(vmcr->d_theta-0.0f)
				+LQR_K[8]*(-(chassis->x_filter + chassis_x_offset)-0.0f)*power_limit
				+LQR_K[9]*(chassis->speed_pid_output)*power_limit
				+LQR_K[10]*(-chassis->myPithR-chassis_pitch_offset)  
				+LQR_K[11]*(-chassis->myPithGyroR-0.0f));//髋关节输出力矩

	chassis->wheel_motor[0].wheel_T=chassis->wheel_motor[0].wheel_T-chassis->turn_T - chassis->Spin_T;	//轮毂电机输出力矩
	/* A stopped chassis must not retain a saturated internal wheel command.
	 * The CAN path already sends zero while start_flag is clear; clear the
	 * shared state here as well so a later re-arm cannot inherit stale torque. */
	if (!chassis->start_flag)
	{
		chassis->wheel_motor[0].wheel_T = 0.0f;
		chassis->wheel_motor[1].wheel_T = 0.0f;
	}

    /* Friction compensation is useful while translating, but its fixed
     * offset is a disturbance to the small torques used for standing and
     * gives the wheels a kick at the exact moment motion is released. */
    if (chassis_motion_active)
        chassis->wheel_motor[0].wheel_T = chassis_wheel_torque_compensate(chassis->wheel_motor[0].wheel_T);
		
	mySaturate(&chassis->wheel_motor[0].wheel_T,-4.5f,4.5f);	
	
	vmcr->Tp=vmcr->Tp-chassis->leg_tp;//髋关节输出力矩

    /* Recovery/jump keep their original roll law. Normal balance below
     * publishes the shared support-budgeted correction for both legs. */
    chassis_roll_debug_t roll_debug;
    roll_debug.angle = chassis->roll;
    roll_debug.rate = ins->Gyro[1];
    roll_debug.request = RollR_Pid.Kp*(chassis->roll_set + 0.012f - roll_debug.angle)
                      - RollR_Pid.Kd*roll_debug.rate;
    roll_debug.applied = roll_debug.request;
    roll_debug.tick_ms = HAL_GetTick();
	
    /* Keep the two leg tasks from interleaving a recovery-state handoff.
     * CAN/IMU interrupts remain enabled during these short calculations. */
    vTaskSuspendAll();
    chassis_roll_debug = roll_debug;
    chassis->now_roll_set = roll_debug.applied;
    uint8_t recovery_cycle = (chassis->recover_flag != 0);
	if(recovery_cycle){
		chassisR_RecoverFromRollover(chassis,vmcr,leg,LegSwing);
	}
	else{
		jump_loop_r(chassis,vmcr,leg);
	}
    /* Consume the paired force/pose before the scheduler can run its peer. */
    chassis->right_liftoff_flag=chassis_support_liftoff(chassis,vmcr,ins,0u);
    if (trace_ring) {
        trace.roll_force = chassis->now_roll_set;
        trace.roll_angle = chassis_roll_debug.angle;
        trace.roll_rate = chassis_roll_debug.rate;
        trace.roll_request = chassis_roll_debug.request;
        trace.roll_tick_ms = chassis_roll_debug.tick_ms;
        trace.centrifugal = ins->Centrifugal;
    }
    (void)xTaskResumeAll();

    if (!chassis->start_flag) return; /* A rejected paired sample stopped both sides. */

	//上台阶检测
	if((vmcr->d_theta < -3.0f || left.d_theta < -3.0f) && chassis->leg_set >= Leg_length_max && fabs(chassis->v_set) > 0.5f){
		Step_detection_flag++;
		if(Step_detection_flag >= 10){
			step_flag = 1;
			leg_target = Leg_length;
		}
	}
	else{
		if (Step_detection_flag > 0u) --Step_detection_flag;
	}
	
    if (trace_ring)
        trace.wheel_before_ground = chassis->wheel_motor[0].wheel_T;
	if(chassis->jump_status_r == 2){chassis->right_liftoff_flag = 1;}

	if(!recovery_cycle){
		//倒地自起不需要检测是否离地
		if(chassis->right_liftoff_flag==1&&vmcr->leg_flag==0&& chassis->leg_left_set>Leg_length_min+0.01f){
			//当腿离地并且遥控器没有在控制腿的伸缩时，才认为离地
			chassis->wheel_motor[0].wheel_T=0.0f;
			vmcr->Tp=-(LQR_K[6]*(angle_wrap(vmcr->theta,2.0f*pi)+LQR_theta_err)+ LQR_K[7]*(vmcr->d_theta-0.0f));
			chassis->x_filter=0.0f;
			chassis->x_set=chassis->x_filter;
			chassis->turn_set=chassis->total_yaw;
			vmcr->Tp=vmcr->Tp-chassis->leg_tp;
		}
		else{//没有离地
			vmcr->leg_flag=0;//置为0
		}
	}
	

	if(step_flag == 1){
		if(LegR_Swing_flag == 0){
			LegR_Swing_target = vmcr->theta;
			LegR_Swing_flag = 1;
		}
		slope_following_constant(pi*1.4f,&LegR_Swing_target,0.2f);
		chassis->wheel_motor[0].wheel_T = 0.0f;
		vmcr->Tp = PID_Calc_Ring(LegSwing,vmcr->theta,LegR_Swing_target,2*pi);
		vmcr->F0 = -PID_Calc(leg,vmcr->L0,Leg_length_max) + Leg_sbring;
		if(left.theta > pi && left.theta < pi*1.5f && right.theta < pi*1.5f && right.theta > pi)         //上台阶第一阶段退出条件
		{
			step_time++;
			if(step_time >= 40){
				chassis_move.recover_flag = 1;                                                          //利用自启动，实现上台阶第二阶段的启动
				step_flag = 0;
				LegR_Swing_flag = 0;
				LegR_Swing_target = 0;
				LegL_Swing_flag = 0;
				LegL_Swing_target = 0;
				step_time = 0;
			}
		}
	}





    if (trace_ring) trace.force_raw = vmcr->F0;
	mySaturate(&vmcr->F0,-260.0f,260.0f);//限幅

	VMC_calc_2(vmcr);//计算期望的关节输出力矩

	//额定扭矩
    mySaturate(&vmcr->torque_set[1],-40.0f,40.0f);
	mySaturate(&vmcr->torque_set[0],-40.0f,40.0f);
    if (trace_ring) {
        trace.flags |= ((uint32_t)recovery_cycle << 1)
            | ((uint32_t)(chassis->recover_flag != 0u) << 2)
            | ((uint32_t)(chassis->right_liftoff_flag != 0u) << 3)
            | ((uint32_t)(chassis->spin_flag != 0u) << 4)
            | ((uint32_t)(step_flag != 0u) << 5)
            | ((uint32_t)(chassis->start_flag != 0u) << 6)
            | ((uint32_t)chassis->jump_status_r << 8)
            | ((uint32_t)chassis_control_mode << 16);
        trace.length_target = leg->set;
        trace.normal_length_target = chassis->leg_right_set;
        trace.leg_p = leg->Pout;
        trace.leg_d = leg->Dout;
        trace.force_limited = vmcr->F0;
        trace.hip_torque = vmcr->Tp;
        trace.leg_tp = chassis->leg_tp;
        trace.turn_torque = chassis->turn_T;
        trace.wheel_final = chassis->wheel_motor[0].wheel_T;
        trace.joint_0 = vmcr->torque_set[0];
        trace.joint_1 = vmcr->torque_set[1];
        chassis_trace_commit(trace_ring, &trace);
    }
	lqr_right_tick_ms = HAL_GetTick();
	lqr_right_active = (uint8_t)(chassis->start_flag && !recovery_cycle &&
		!chassis->right_liftoff_flag && !step_flag && chassis->jump_status_r != 2u);

}

void mySaturate(float *in,float min,float max)
{
  if(*in < min){
    *in = min;
  }
  else if(*in > max){
    *in = max;
  }
}

void jump_loop_r(chassis_t *chassis,vmc_leg_t *vmcr,PidTypeDef *leg)
{
    if (!chassis->start_flag || chassis->jump_flag || step_flag)
        chassis_support_reset();
	if(chassis->jump_flag == 1){
		if(chassis->jump_status_r == 0){
			vmcr->F0=Mg/arm_cos_f32(vmcr->theta) + PID_Calc(leg,vmcr->L0,0.12f) - chassis->now_roll_set;//前馈+pd
			if(vmcr->L0<0.2f){
				chassis->jump_time_r++;
			}
			if(chassis->jump_time_r>=10&&chassis->jump_time_l>=10){
				chassis->jump_time_r = 0;
				chassis->jump_status_r = 1;
				chassis->jump_time_l = 0;
				chassis->jump_status_l = 1;
			}
		}
		else if(chassis->jump_status_r == 1){
			vmcr->F0=200.0f - chassis->now_roll_set;//前馈+pd
			if(vmcr->L0>0.35f){
				chassis->jump_time_r++;
			}
			if(chassis->jump_time_r>=10&&chassis->jump_time_l>=10){
				chassis->jump_time_r = 0;
				chassis->jump_status_r = 2;
				chassis->jump_time_l = 0;
				chassis->jump_status_l = 2;
			}
		}
		else if(chassis->jump_status_r == 2){
			vmcr->F0=PID_Calc(leg,vmcr->L0,0.18f);//前馈+pd
			if(vmcr->L0<0.22f)
			{
				chassis->jump_time_r++;
			}
			if(chassis->jump_time_r>=30&&chassis->jump_time_l>=30)
			{
				chassis->jump_time_r = 0;
				chassis->jump_status_r = 3;
				chassis->jump_time_l = 0;
				chassis->jump_status_l = 3;
			}
		}
		else if(chassis->jump_status_r == 3){
			vmcr->F0=Mg/arm_cos_f32(vmcr->theta) + PID_Calc(leg,vmcr->L0,chassis->leg_right_set + 0.08f) - chassis->now_roll_set;//前馈+pd
			
			if(vmcr->L0<(chassis->leg_right_set + 0.06f))
			{
				chassis->jump_time_r++;
			}
			if(chassis->jump_time_r>=50&&chassis->jump_time_l>=50)
			{
				chassis->jump_time_r = 0;
				chassis->jump_status_r = 4;
				chassis->jump_time_l = 0;
				chassis->jump_status_l = 4;
			}
		}
		else{
			vmcr->F0=Mg/arm_cos_f32(vmcr->theta) + PID_Calc(leg,vmcr->L0,chassis->leg_right_set) - chassis->now_roll_set;//前馈+pd
		}

		if(chassis->jump_status_r == 4&&chassis->jump_status_l == 4){
			chassis->jump_flag = 0;
			chassis->jump_time_r = 0;
			chassis->jump_status_r = 0;
			chassis->jump_time_l = 0;
			chassis->jump_status_l = 0;
		}
	}
	else{
		if(cushioning_flag_last == 0 && cushioning_flag == 1 && fabs(chassis->leg_set - Leg_length_mid) > 0.001f){
			leg_target = Leg_length_mid;
		}
		else if(cushioning_flag_last == 0 && cushioning_flag == 1 && fabs(chassis->leg_set - Leg_length_mid) < 0.001f)
		{
			leg_target = Leg_length;
		}

		if(mount_step_flag_last == 0 && mount_step_flag == 1 && fabs(chassis->leg_set - (Leg_length_max - 0.08f)) > 0.001f && chassis->leg_set < Leg_length_max - 0.08f){
			leg_target = Leg_length_max - 0.08f;
		}
		else if(mount_step_flag_last == 0 && mount_step_flag == 1 && fabs(chassis->leg_set - Leg_length_max) > 0.001f)
		{
			leg_target = Leg_length_max;
		}
		else if(mount_step_flag_last == 0 && mount_step_flag == 1 && fabs(chassis->leg_set - Leg_length_max) < 0.001f){
			leg_target = Leg_length;
		}


		mount_step_flag_last = mount_step_flag;
		cushioning_flag_last = cushioning_flag;

		slope_following(&leg_target,&chassis->leg_set,0.0014f);
        /* M1 timing: the command task publishes both leg PID references. */

        if (chassis->start_flag && !step_flag) {
            vmcr->F0 = chassis_normal_support(chassis, 0u);
            return; /* Paired allocator already uses the final F0 sign. */
        }
		vmcr->F0=Mg/arm_cos_f32(vmcr->theta) + PID_Calc(leg,vmcr->L0,chassis->leg_right_set) - chassis->now_roll_set - Leg_sbring - INS.Centrifugal * Centrifugal_Force_K * chassis_move.spin_flag;//前馈+pd

	}
		vmcr->F0 = -vmcr->F0;
}


/* Compiled inside the existing chassisR_task.c translation unit.
 * Each ring has one writer: its own chassis task. No shared write cursor,
 * extra communication, interrupt mask changes, or floating-point arithmetic. */
volatile chassis_trace_ring_t chassis_trace_right;
volatile chassis_trace_ring_t chassis_trace_left;
chassis_roll_debug_t chassis_roll_debug;
#define DEFINE_LQR_CHANNELS(side) \
	volatile float lqr_##side##_wheel_theta, lqr_##side##_wheel_theta_rate; \
	volatile float lqr_##side##_wheel_position, lqr_##side##_wheel_speed_pid; \
	volatile float lqr_##side##_wheel_pitch, lqr_##side##_wheel_pitch_rate; \
	volatile float lqr_##side##_wheel_sum; \
	volatile float lqr_##side##_hip_theta, lqr_##side##_hip_theta_rate; \
	volatile float lqr_##side##_hip_position, lqr_##side##_hip_speed_pid; \
	volatile float lqr_##side##_hip_pitch, lqr_##side##_hip_pitch_rate; \
	volatile float lqr_##side##_hip_sum; \
	volatile uint32_t lqr_##side##_tick_ms; \
	volatile uint8_t lqr_##side##_active
DEFINE_LQR_CHANNELS(right);
DEFINE_LQR_CHANNELS(left);
#undef DEFINE_LQR_CHANNELS
typedef char chassis_trace_sample_is_140_bytes[
    sizeof(chassis_trace_sample_t) == 140u ? 1 : -1];
typedef char chassis_trace_storage_below_160k[
    sizeof(chassis_trace_ring_t) * 2u <= 160u * 1024u ? 1 : -1];

volatile chassis_trace_ring_t *chassis_trace_begin(uint32_t side,
    uint32_t enabled, uint32_t tick_ms, chassis_trace_sample_t *sample)
{
    volatile chassis_trace_ring_t *ring = side == CHASSIS_TRACE_RIGHT
        ? &chassis_trace_right : &chassis_trace_left;
    if (!enabled) {
        if (ring->active) {
            ++ring->update_seq;
            __DMB();
            ring->stop_tick_ms = tick_ms;
            ring->active = 0u;
            __DMB();
            ++ring->update_seq;
        }
        return 0;
    }
    if (!ring->active) {
        ++ring->update_seq;
        __DMB();
        ring->magic = CHASSIS_TRACE_MAGIC;
        ring->version = 2u;
        ring->sample_bytes = sizeof(chassis_trace_sample_t);
        ring->capacity = CHASSIS_TRACE_CAPACITY;
        ++ring->epoch;
        ring->head = ring->count = ring->total = 0u;
        ring->start_tick_ms = tick_ms;
        ring->stop_tick_ms = 0u;
        ring->first_valid = ring->balance_valid = 0u;
        ring->active = 1u;
        __DMB();
        ++ring->update_seq;
    }
    sample->tick_ms = tick_ms;
    sample->cycle = 0u;
    sample->flags = 1u;
    return ring;
}

static void chassis_trace_copy(volatile chassis_trace_sample_t *dest,
    const chassis_trace_sample_t *source, uint32_t cycle)
{
    dest->cycle = 0u;
    __DMB();
    *dest = *source;
    __DMB();
    dest->cycle = cycle;
}

void chassis_trace_commit(volatile chassis_trace_ring_t *ring,
    const chassis_trace_sample_t *sample)
{
    uint32_t cycle;
    if (!ring || !ring->active) return;
    cycle = ring->total + 1u;
    ++ring->update_seq;
    __DMB();
    chassis_trace_copy(&ring->samples[ring->head], sample, cycle);
    if (!ring->first_valid) {
        chassis_trace_copy(&ring->first, sample, cycle);
        ring->first_valid = 1u;
    }
    if (!ring->balance_valid && !(sample->flags & 2u)) {
        chassis_trace_copy(&ring->first_balance, sample, cycle);
        ring->balance_valid = 1u;
    }
    ring->head = (ring->head + 1u) & (CHASSIS_TRACE_CAPACITY - 1u);
    if (ring->count < CHASSIS_TRACE_CAPACITY) ++ring->count;
    ring->total = cycle;
    __DMB();
    ++ring->update_seq;
}
