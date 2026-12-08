/**
  *********************************************************************
  * @file      chassisL_task.c/h
  * @brief     该任务控制左半部分的电机，分别是两个DM8009，这两个电机挂载在can2总线上
  * @note       
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */
	
#include "chassisL_task.h"
#include "chassis_trace.h"
#include "fdcan.h"
#include "VMC_calc.h"

#include "INS_task.h"
#include "external_imu_uart.h"
#include "cmsis_os.h"
#include "pid.h"

#include "debug_task.h"
#include "dr16_task.h"

#include "chassisR_task.h"

vmc_leg_t left;

float LQR_K_L[12];

extern float LQR_K_R[12];

extern float Poly_Coefficient[12][4];

extern chassis_t chassis_move;
		
PidTypeDef LegL_Pid;
PidTypeDef LegSwingL_Pid;
extern INS_t INS;

extern uint8_t Recover_return_flag;
extern Host_Ctrl_t host_ctrl;	
float LegL_Swing_target;
float LegL_Swing_flag = 0;
float LegL_length_target;
uint8_t LegL_Swing_slope_flag = 0;
float LegL_Swing_slope_value = 0;
float LegL_length_slope_value = 0;
uint8_t LegL_Swing_Dir;
uint16_t LegL_waypoint_ticks;
uint8_t LegL_Swing_start_flag = 0;

uint32_t CHASSL_TIME=1;	

// extern uint8_t control_mode;
extern float LQR_theta_err;
extern float chassis_x_set;


extern float pitch_Pid_output;
extern float power_limit;
extern uint8_t step_flag;
extern float chassis_pitch_offset;
extern uint8_t slowstart_flag;
void ChassisL_task(void)
{
	memcpy(LQR_K_L,LQR_K_R,sizeof(LQR_K_R));
 	 while(INS.ins_flag==0)
	{//等待加速度收敛
	  	osDelay(1);
	}
  	ChassisL_init(&chassis_move,&left,&LegL_Pid);//初始化左边两个关节电机和左边轮毂电机的id和控制模式、初始化腿部
	LegSwingL_pid_init(&LegSwingL_Pid);

	while(1)
	{
		chassisL_feedback_update(&chassis_move,&left,&INS);//更新数据
		
		chassisL_control_loop(&chassis_move,&left,&INS,LQR_K_L,&LegL_Pid,&LegSwingL_Pid);//控制计算
   		
		chassisL_DetectFall();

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
				mit_ctrl(&hfdcan2,chassis_move.joint_motor[3].para.id, 0.0f, 0.0f,0.0f, 0.0f,left.torque_set[0]);//left.torque_set[1]
				osDelay(CHASSL_TIME);
				mit_ctrl(&hfdcan2,chassis_move.joint_motor[2].para.id, 0.0f, 0.0f,0.0f, 0.0f,left.torque_set[1]);
				osDelay(CHASSL_TIME);
				rm3508_settorque(&hfdcan2,1, -chassis_move.wheel_motor[1].wheel_T);//左边边轮毂电机
				osDelay(CHASSL_TIME);
			}
			else
			{
				mit_ctrl(&hfdcan2,chassis_move.joint_motor[3].para.id, 0.0f, 0.0f,0.0f, 0.0f,0.0f);//left.torque_set[1]
				osDelay(CHASSL_TIME);
				mit_ctrl(&hfdcan2,chassis_move.joint_motor[2].para.id, 0.0f, 0.0f,0.0f, 0.0f,0.0f);
				osDelay(CHASSL_TIME);
				rm3508_settorque(&hfdcan2,1, 0);//左边边轮毂电机
				osDelay(CHASSL_TIME);
			}
		}
		else{
			mit_ctrl(&hfdcan2,chassis_move.joint_motor[3].para.id, 0.0f, 0.0f,0.0f, 0.0f,0.0f);//left.torque_set[1]
			osDelay(CHASSL_TIME);
			mit_ctrl(&hfdcan2,chassis_move.joint_motor[2].para.id, 0.0f, 0.0f,0.0f, 0.0f,0.0f);
			osDelay(CHASSL_TIME);
			rm3508_settorque(&hfdcan2,1, 0);//左边边轮毂电机
			osDelay(CHASSL_TIME);
		}
	}
}

void ChassisL_init(chassis_t *chassis,vmc_leg_t *vmc,PidTypeDef *legl)
{
  const static float legl_pid[3] = {LEG_PID_KP, LEG_PID_KI,LEG_PID_KD};

	joint_motor_init(&chassis->joint_motor[2],6,MIT_MODE);//发送id为6
	joint_motor_init(&chassis->joint_motor[3],8,MIT_MODE);//发送id为8
	
	VMC_init(vmc);//给杆长赋值
	
	PID_init(legl, PID_POSITION,legl_pid, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT);//腿长pid

	for(int j=0;j<10;j++)
	{
	  eliminate_error_motor_mode(&hfdcan2,chassis->joint_motor[3].para.id,chassis->joint_motor[3].mode);
	  osDelay(1);
	}
	for(int j=0;j<10;j++)
	{
	  eliminate_error_motor_mode(&hfdcan2,chassis->joint_motor[2].para.id,chassis->joint_motor[2].mode);
	  osDelay(1);
	}

	for(int j=0;j<10;j++)
	{
	  enable_motor_mode(&hfdcan2,chassis->joint_motor[3].para.id,chassis->joint_motor[3].mode);
	  osDelay(1);
	}
	for(int j=0;j<10;j++)
	{
	  enable_motor_mode(&hfdcan2,chassis->joint_motor[2].para.id,chassis->joint_motor[2].mode);
	  osDelay(1);
	}
}

void LegSwingL_pid_init(PidTypeDef *LegSwing_pid)
{
	const static float LegSwing[3] = {LegSwing_PID_KP, LegSwing_PID_KI, LegSwing_PID_KD};
	
	PID_init(LegSwing_pid, PID_POSITION, LegSwing, LegSwing_PID_MAX_OUT,LegSwing_PID_MAX_IOUT);
}

void chassisL_feedback_update(chassis_t *chassis,vmc_leg_t *vmc,INS_t *ins)
{
	vmc->phi1=pi/2.0f+chassis->joint_motor[3].para.pos * 0.25f;
	vmc->phi4=pi/2.0f+chassis->joint_motor[2].para.pos * 0.25f;
		
	chassis->myPithL=0.0f-ins->FilterPitch;
	chassis->myPithGyroL=0.0f-ins->FilterPitchGyro;
	
}

uint8_t chassisL_RecoverFromRollover(chassis_t *chassis,vmc_leg_t *vmcl,PidTypeDef *leg,PidTypeDef *LegSwing)
{
    chassis_support_reset();
    if (!chassis->start_flag) {
        LegL_Swing_flag = 0;
        LegL_Swing_slope_flag = 0;
        LegL_waypoint_ticks = 0;
        vmcl->Tp = vmcl->F0 = 0.0f;
        chassis->wheel_motor[1].wheel_T = 0.0f;
        return 0;
    }
    if (chassis->recover_flag == 2u) {
        if (LegL_Swing_flag == 0) {
            LegL_Swing_target = angle_wrap(vmcl->phi0, 2.0f*pi);
            LegL_length_target = vmcl->L0;
            LegL_Swing_Dir = chassis->myPithR > 0.0f;
            LegL_Swing_slope_flag = 0;
            LegL_waypoint_ticks = 0;
            PID_clear(leg); PID_clear(LegSwing);
            LegL_Swing_flag = 1;
        }
        chassis_rollover_target(vmcl->phi0, vmcl->d_phi0, LegL_Swing_Dir,
                                &LegL_Swing_target, &LegL_Swing_slope_value,
                                &LegL_Swing_slope_flag, &LegL_waypoint_ticks);
        LegL_length_slope_value = LegL_Swing_slope_flag <= 1u ? Leg_length_min : Leg_length_max;
        vmcl->Tp = PID_Calc_Ring(LegSwing,vmcl->phi0,LegL_Swing_target,2.0f*pi);
        slope_following(&LegL_length_slope_value,&LegL_length_target,0.0035f);
        vmcl->F0 = -(PID_Calc(leg,vmcl->L0,LegL_length_target) - Leg_sbring);
        chassis->wheel_motor[1].wheel_T = 0.0f;
        return 1;
    }
    if (chassis->recover_flag == 1u && LegL_Swing_start_flag) {
        if (LegL_Swing_flag == 0) {
            LegL_Swing_target = angle_wrap(vmcl->theta, 2.0f*pi);
            LegL_length_target = vmcl->L0;
            PID_clear(leg); PID_clear(LegSwing);
            LegL_Swing_flag = 1;
        }
        /* Upright self-start takes the shortest arc to zero on either side. */
        LegL_Swing_slope_flag = 2;
        LegL_Swing_slope_value = 0.0f;
        angle_slope_following(0.0f, &LegL_Swing_target, 0.012f);
        LegL_length_slope_value = chassis_recovery_length_goal(vmcl->theta, LegL_Swing_target, chassis->myPithL);
        vmcl->Tp = -PID_Calc_Ring(LegSwing,vmcl->theta,LegL_Swing_target,2.0f*pi);
        /* Match right-side low capture; normal rise follows under LQR. */
        slope_following(&LegL_length_slope_value,&LegL_length_target,0.004f);
        vmcl->F0 = -(PID_Calc(leg,vmcl->L0,LegL_length_target) - Leg_sbring
            + chassis_recovery_support(angle_wrap(vmcl->theta,2.0f*pi), LegL_Swing_target,
                                       chassis->myPithL, LegL_Swing_slope_flag));
        chassis->wheel_motor[1].wheel_T = 0.0f;
        return 1;
    }
    vmcl->Tp = vmcl->F0 = 0.0f;
    chassis->wheel_motor[1].wheel_T = 0.0f;
    return 0;
}

void chassisL_DetectFall(void)
{
	if(chassis_move.recover_flag==0){
		if(chassis_move.myPithR > 0.6f || chassis_move.myPithR < -0.6f)
		{
			chassis_move.start_flag=0;
		}
	}
}

void chassisL_control_loop(chassis_t *chassis,vmc_leg_t *vmcl,INS_t *ins,float *LQR_K,PidTypeDef *leg,PidTypeDef *LegSwing)
{
    chassis_trace_sample_t trace;
    volatile chassis_trace_ring_t *trace_ring = chassis_trace_begin(
        CHASSIS_TRACE_LEFT, chassis->start_flag, HAL_GetTick(), &trace);
	/* Publish a heartbeat before pose validation can return early. */
	lqr_left_tick_ms = HAL_GetTick();
	lqr_left_active = 0u;

	if (!chassis_kinematics_update(chassis,vmcl,ins,((float)CHASSL_TIME)*3.0f/1000.0f,1u)) return;

	for(int i=0;i<12;i++) 
	{
		LQR_K[i]=LQR_K_calc(&Poly_Coefficient[i][0],vmcl->L0);
	}


    if (trace_ring) {
        trace.length = vmcl->L0;
        trace.length_rate = vmcl->d_L0;
        trace.theta = vmcl->theta;
        trace.theta_rate = vmcl->d_theta;
        trace.pitch_raw = ins->Pitch;
        trace.pitch_used = chassis->myPithL;
        trace.gyro_raw = ins->Gyro[0];
        trace.gyro_used = chassis->myPithGyroL;
        trace.velocity = chassis->v_filter;
        trace.velocity_target = chassis->v_set;
        trace.position = chassis->x_filter;
        trace.position_target = chassis->x_set;
        trace.speed_pid = chassis->speed_pid_output;
    }
	lqr_left_wheel_theta = LQR_K[0]*(angle_wrap(vmcl->theta,2.0f*pi)+LQR_theta_err);
	lqr_left_wheel_theta_rate = LQR_K[1]*vmcl->d_theta;
	lqr_left_wheel_position = LQR_K[2]*(-(chassis->x_filter + chassis_x_offset))*power_limit;
	lqr_left_wheel_speed_pid = LQR_K[3]*chassis->speed_pid_output*power_limit;
	lqr_left_wheel_pitch = LQR_K[4]*(chassis->myPithL-chassis_pitch_offset);
	lqr_left_wheel_pitch_rate = LQR_K[5]*chassis->myPithGyroL;
	lqr_left_wheel_sum = lqr_left_wheel_theta + lqr_left_wheel_theta_rate
		+ lqr_left_wheel_position + lqr_left_wheel_speed_pid
		+ lqr_left_wheel_pitch + lqr_left_wheel_pitch_rate;
	lqr_left_hip_theta = LQR_K[6]*(angle_wrap(vmcl->theta,2.0f*pi)+LQR_theta_err);
	lqr_left_hip_theta_rate = LQR_K[7]*vmcl->d_theta;
	lqr_left_hip_position = LQR_K[8]*(-(chassis->x_filter + chassis_x_offset))*power_limit;
	lqr_left_hip_speed_pid = LQR_K[9]*chassis->speed_pid_output*power_limit;
	lqr_left_hip_pitch = LQR_K[10]*(chassis->myPithL-chassis_pitch_offset);
	lqr_left_hip_pitch_rate = LQR_K[11]*chassis->myPithGyroL;
	lqr_left_hip_sum = lqr_left_hip_theta + lqr_left_hip_theta_rate
		+ lqr_left_hip_position + lqr_left_hip_speed_pid
		+ lqr_left_hip_pitch + lqr_left_hip_pitch_rate;
	chassis->wheel_motor[1].wheel_T=(LQR_K[0]*(angle_wrap(vmcl->theta,2.0f*pi)+LQR_theta_err)
									+LQR_K[1]*(vmcl->d_theta-0.0f)
									+LQR_K[2]*(0.0f-(chassis->x_filter + chassis_x_offset))*power_limit
									+LQR_K[3]*(chassis->speed_pid_output)*power_limit
									+LQR_K[4]*(chassis->myPithL-chassis_pitch_offset)
									+LQR_K[5]*(chassis->myPithGyroL-0.0f));
	
	//右边髋关节输出力矩				
	vmcl->Tp=(LQR_K[6]*(angle_wrap(vmcl->theta,2.0f*pi)+LQR_theta_err)
				+LQR_K[7]*(vmcl->d_theta-0.0f)
				+LQR_K[8]*(0.0f-(chassis->x_filter + chassis_x_offset))*power_limit
				+LQR_K[9]*(chassis->speed_pid_output)*power_limit
				+LQR_K[10]*(chassis->myPithL-chassis_pitch_offset)
				+LQR_K[11]*(chassis->myPithGyroL-0.0f));
	

	
	chassis->wheel_motor[1].wheel_T= chassis->wheel_motor[1].wheel_T-chassis->turn_T + chassis->Spin_T;	//轮毂电机输出力矩

	if (!chassis->start_flag) chassis->wheel_motor[1].wheel_T = 0.0f;
    /* Match the right side: do not add a friction kick while balancing in
     * place or during the first cycles after a stop command. */
    if (chassis_motion_active)
        chassis->wheel_motor[1].wheel_T = chassis_wheel_torque_compensate(chassis->wheel_motor[1].wheel_T);

	mySaturate(&chassis->wheel_motor[1].wheel_T,-4.5f,4.5f);
	
	vmcl->Tp=vmcl->Tp-chassis->leg_tp;//髋关节输出力矩

    /* Match the right leg's short recovery-state scheduling guard. */
    vTaskSuspendAll();
    uint8_t recovery_cycle = (chassis->recover_flag != 0);
	if(recovery_cycle)
	{
		chassisL_RecoverFromRollover(chassis,vmcl,leg,LegSwing);
	}
	else
	{
		jump_loop_l(chassis,vmcl,leg);
	}
    /* Consume the paired force/pose before the scheduler can run its peer. */
    chassis->left_liftoff_flag=chassis_support_liftoff(chassis,vmcl,ins,1u);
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

    if (trace_ring)
        trace.wheel_before_ground = chassis->wheel_motor[1].wheel_T;
	if(chassis->jump_status_l == 2){chassis->left_liftoff_flag = 1;}
	
	 if(!recovery_cycle)
	 {
		//倒地自起不需要检测是否离地
		if(chassis->left_liftoff_flag==1&&vmcl->leg_flag==0&& chassis->leg_left_set>Leg_length_min+0.01f)
		{
			//当两腿同时离地并且遥控器没有在控制腿的伸缩时，才认为离地
			chassis->wheel_motor[1].wheel_T=0.0f;
			vmcl->Tp=LQR_K[6]*(angle_wrap(vmcl->theta,2.0f*pi)+LQR_theta_err)+ LQR_K[7]*(vmcl->d_theta-0.0f);

			chassis->x_filter=0.0f;//对位移清零
			chassis->x_set=chassis->x_filter;
			chassis->turn_set=chassis->total_yaw;
			vmcl->Tp=vmcl->Tp-chassis->leg_tp;		
		}
		else
		{
			//没有离地
			vmcl->leg_flag=0;//置为0
		}
	 }


	if(step_flag == 1){

		if(LegL_Swing_flag == 0){
			LegL_Swing_target = vmcl->theta;
			LegL_Swing_flag = 1;
		}

		slope_following_constant(pi*1.4f,&LegL_Swing_target,0.2f);

		chassis->wheel_motor[1].wheel_T = 0.0f;
		vmcl->Tp = -PID_Calc_Ring(LegSwing,vmcl->theta,LegL_Swing_target,2*pi);
		vmcl->F0 = -PID_Calc(leg,vmcl->L0,Leg_length_max) + Leg_sbring;
	}

    if (trace_ring) trace.force_raw = vmcl->F0;
	mySaturate(&vmcl->F0,-260.0f,260.0f);//限幅

	VMC_calc_2(vmcl);//计算期望的关节输出力矩

  //额定扭矩
	mySaturate(&vmcl->torque_set[1],-40.0f,40.0f);
	mySaturate(&vmcl->torque_set[0],-40.0f,40.0f);
    if (trace_ring) {
        trace.flags |= ((uint32_t)recovery_cycle << 1)
            | ((uint32_t)(chassis->recover_flag != 0u) << 2)
            | ((uint32_t)(chassis->left_liftoff_flag != 0u) << 3)
            | ((uint32_t)(chassis->spin_flag != 0u) << 4)
            | ((uint32_t)(step_flag != 0u) << 5)
            | ((uint32_t)(chassis->start_flag != 0u) << 6)
            | ((uint32_t)chassis->jump_status_l << 8)
            | ((uint32_t)chassis_control_mode << 16);
        trace.length_target = leg->set;
        trace.normal_length_target = chassis->leg_left_set;
        trace.leg_p = leg->Pout;
        trace.leg_d = leg->Dout;
        trace.force_limited = vmcl->F0;
        trace.hip_torque = vmcl->Tp;
        trace.leg_tp = chassis->leg_tp;
        trace.turn_torque = chassis->turn_T;
        trace.wheel_final = chassis->wheel_motor[1].wheel_T;
        trace.joint_0 = vmcl->torque_set[0];
        trace.joint_1 = vmcl->torque_set[1];
        chassis_trace_commit(trace_ring, &trace);
    }
	lqr_left_tick_ms = HAL_GetTick();
	lqr_left_active = (uint8_t)(chassis->start_flag && !recovery_cycle &&
		!chassis->left_liftoff_flag && !step_flag && chassis->jump_status_l != 2u);


}
void jump_loop_l(chassis_t *chassis,vmc_leg_t *vmcl,PidTypeDef *leg)
{
    if (!chassis->start_flag || chassis->jump_flag || step_flag)
        chassis_support_reset();
	if(chassis->jump_flag == 1)
	{
		if(chassis->jump_status_l == 0)
		{
			vmcl->F0= Mg/arm_cos_f32(vmcl->theta) + PID_Calc(leg,vmcl->L0,0.12f) + chassis->now_roll_set ;//前馈+pd
			if(vmcl->L0<0.2f)
			{
				chassis->jump_time_l++;
			}
		}
		else if(chassis->jump_status_l == 1)
		{
			vmcl->F0= 200.0f + chassis->now_roll_set;
			if(vmcl->L0>0.35f)
			{
				chassis->jump_time_l++;
			}
		}
		else if(chassis->jump_status_l == 2)
		{
			vmcl->F0=PID_Calc(leg,vmcl->L0,0.18f);//前馈+pd
			if(vmcl->L0<0.22f)
			{
				chassis->jump_time_l++;
			}
		}
		else if(chassis->jump_status_l == 3)
		{
			vmcl->F0=Mg/arm_cos_f32(vmcl->theta) + PID_Calc(leg,vmcl->L0,chassis->leg_right_set + 0.08f) + chassis->now_roll_set;//前馈+pd
			if(vmcl->L0<(chassis->leg_right_set + 0.06f))
			{
				chassis->jump_time_l++;
			}
		}
		else
		{
			vmcl->F0=Mg/arm_cos_f32(vmcl->theta) + PID_Calc(leg,vmcl->L0,chassis->leg_left_set) + chassis->now_roll_set ;//前馈+pd
		}

	}
	else
	{
        if (chassis->start_flag && !step_flag) {
            vmcl->F0 = chassis_normal_support(chassis, 1u);
            return; /* Paired allocator already uses the final F0 sign. */
        }
		vmcl->F0=Mg/arm_cos_f32(vmcl->theta) + PID_Calc(leg,vmcl->L0,chassis->leg_left_set) + chassis->now_roll_set - Leg_sbring + INS.Centrifugal * Centrifugal_Force_K * chassis_move.spin_flag;//前馈+pd		
	}
	vmcl->F0 = -vmcl->F0;
}
