/**
  *********************************************************************
  * @file      observe_task.c/h
  * @brief     该任务是对机体运动速度估计，用于抑制打滑
  * @note       
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */
	
#include "observe_task.h"
#include "kalman_filter.h"
#include "cmsis_os.h"
#include "dr16_task.h"

#include "debug_task.h"

#include "FirstOrderKalman.h"
#include <math.h>

KalmanFilter_t vaEstimateKF;	   // 卡尔曼滤波器结构体

First_KalmanFilter v_FKfilter;
extern Host_Ctrl_t host_ctrl;

float vaEstimateKF_F[4] = {1.0f, 0.003f, 
                           0.0f, 1.0f};	   // 状态转移矩阵，控制周期为0.001s

float vaEstimateKF_P[4] = {1.0f, 0.0f,
                           0.0f, 1.0f};    // 后验估计协方差初始值

float vaEstimateKF_Q[4] = {0.5f, 0.0f, 
                           0.0f, 0.5f};    // Q矩阵初始值

float vaEstimateKF_R[4] = {500.0f, 0.0f, 
                            0.0f,  40.0f}; 	
														
float vaEstimateKF_K[4];
													 
const float vaEstimateKF_H[4] = {1.0f, 0.0f,
                                 0.0f, 1.0f};	// 设置矩阵H为常量
														 															 
extern INS_t INS;		
extern chassis_t chassis_move;																 															 
																 
extern vmc_leg_t right;			
extern vmc_leg_t left;	
extern uint8_t spin_flag;
extern uint8_t step_flag;

chassis_observer_debug_t chassis_observer_debug;

float Chassis_ForwardAcceleration(const INS_t *ins)
{
    /* Wheel kinematics measure longitudinal ground velocity. Project the
     * gravity-compensated navigation acceleration onto that heading rather
     * than using a fixed world Y axis (which changes sign after a U-turn).
     * MotionAccel_b already has estimated gravity removed in INS_task. */
    return -arm_sin_f32(ins->Yaw) * ins->MotionAccel_n[0]
           +arm_cos_f32(ins->Yaw) * ins->MotionAccel_n[1];
}

void Chassis_VelocityFeedback_Update(chassis_t *chassis, float wheel_velocity,
                                    float fused_velocity, float dt)
{
    static uint8_t wheel_filter_seeded;
    if (isfinite(wheel_velocity) && isfinite(dt) && dt > 0.0f) {
        if (!wheel_filter_seeded) {
            chassis_observer_debug.wheel_velocity = wheel_velocity;
            wheel_filter_seeded = 1u;
        } else {
            /* 20 ms pole smooths encoder/leg differentiation without the
             * roughly 90 ms lag and DC acceleration bias of the fused state.
             * No velocity deadband: actual slow rolling remains observable. */
            float alpha = dt / (0.02f + dt);
            chassis_observer_debug.wheel_velocity += alpha *
                (wheel_velocity - chassis_observer_debug.wheel_velocity);
        }
    }
    chassis_observer_debug.fused_velocity = fused_velocity;
    chassis_observer_debug.wheel_feedback_active =
        !chassis_motion_active && fabsf(chassis->v_set) < 0.01f &&
        chassis_control_mode != 4u;
    if (chassis_observer_debug.wheel_feedback_active || !isfinite(fused_velocity)) {
        chassis->v_filter = chassis_observer_debug.wheel_velocity;
    } else {
        chassis->v_filter = fused_velocity;
    }
}

void Chassis_PositionHold_Update(chassis_t *chassis, float body_velocity, float dt)
{
    static uint8_t was_motion_active;
    static uint16_t quiet_ticks_after_capture;
    static uint8_t push_integration_armed;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    /* A motion command owns the position reference.  When the command is
     * released, discard the displacement accumulated during that gesture;
     * carrying it into the stationary controller makes the wheels keep
     * driving after the operator has stopped.  The reference is reacquired
     * below after the pose has been quiet for the normal 150 ms guard. */
    if (!chassis_motion_active && was_motion_active) {
        chassis_observer_debug.hold_stable_ticks = 0u;
        chassis_observer_debug.hold_quiet_ticks = 0u;
        chassis_observer_debug.position_hold_active = 0u;
        chassis_observer_debug.hold_push_armed = 0u;
        quiet_ticks_after_capture = 0u;
        push_integration_armed = 0u;
        chassis->x_filter = chassis->x_set = 0.0f;
    }
    was_motion_active = chassis_motion_active ? 1u : 0u;
    /* x_filter is displacement from the most recent stationary reference.
     * Its existing sign and wheel-velocity source match the LQR -x term.
     * Folded/airborne wheel motion cannot establish a ground reference. */
    if (!chassis->start_flag || chassis->start_time_flag || chassis->recover_flag ||
        chassis_motion_active || chassis->jump_flag || step_flag ||
        chassis->left_liftoff_flag || chassis->right_liftoff_flag) {
        chassis_observer_debug.hold_stable_ticks = 0u;
        chassis_observer_debug.hold_quiet_ticks = 0u;
        chassis_observer_debug.position_hold_active = 0u;
        chassis_observer_debug.hold_push_armed = 0u;
        quiet_ticks_after_capture = 0u;
        push_integration_armed = 0u;
        chassis->x_filter = chassis->x_set = 0.0f;
    } else {
        if (!chassis_observer_debug.position_hold_active) {
            uint8_t pose_stable = isfinite(body_velocity) &&
                fabsf(body_velocity) < 0.25f && fabsf(chassis->v_set) < 0.01f &&
                isfinite(chassis->myPithR) && isfinite(chassis->myPithL) &&
                fabsf(chassis->myPithR) < 0.3f && fabsf(chassis->myPithL) < 0.3f &&
                isfinite(chassis->myPithGyroR) && isfinite(chassis->myPithGyroL) &&
                isfinite(right.d_theta) && isfinite(left.d_theta) &&
                isfinite(right.d_L0) && isfinite(left.d_L0) &&
                fabsf(chassis->myPithGyroR) < 0.25f &&
                fabsf(chassis->myPithGyroL) < 0.25f &&
                fabsf(right.d_theta) < 0.5f && fabsf(left.d_theta) < 0.5f &&
                fabsf(right.d_L0) < 0.1f && fabsf(left.d_L0) < 0.1f &&
                isfinite(dt) && dt > 0.0f;

            if (pose_stable) {
                if (chassis_observer_debug.hold_stable_ticks < 50u)
                    chassis_observer_debug.hold_stable_ticks++;
            } else {
                chassis_observer_debug.hold_stable_ticks = 0u;
            }
            if (chassis_observer_debug.hold_stable_ticks >= 50u) {
                chassis_observer_debug.position_hold_active = 1u;
                /* The first quiet window only captures the reference. */
                quiet_ticks_after_capture = 0u;
                push_integration_armed = 0u;
            }
        }
        /* Do not integrate the braking transient before the stationary
         * reference has been acquired. The startup trace showed residual
         * speed above 0.25 m/s immediately after this capture, which was
         * previously written into x_filter and then fed back by LQR.
         * Require a second quiet window before treating fast motion as an
         * external push. */
        if (chassis_observer_debug.position_hold_active) {
            if (!push_integration_armed) {
                if (isfinite(body_velocity) && fabsf(body_velocity) < 0.25f &&
                    isfinite(chassis->v_set) && fabsf(chassis->v_set) < 0.01f) {
                    if (quiet_ticks_after_capture < 50u) ++quiet_ticks_after_capture;
                } else {
                    quiet_ticks_after_capture = 0u;
                }
                if (quiet_ticks_after_capture >= 50u)
                    push_integration_armed = 1u;
            } else if (isfinite(body_velocity) && fabsf(body_velocity) >= 0.25f &&
                       isfinite(dt) && dt > 0.0f) {
                if (!isfinite(chassis->x_filter)) chassis->x_filter = 0.0f;
                chassis->x_filter += body_velocity * dt;
            }
            chassis_observer_debug.hold_quiet_ticks = quiet_ticks_after_capture;
            chassis_observer_debug.hold_push_armed = push_integration_armed;
        } else {
            quiet_ticks_after_capture = 0u;
            push_integration_armed = 0u;
            chassis_observer_debug.hold_quiet_ticks = 0u;
            chassis_observer_debug.hold_push_armed = 0u;
            chassis->x_filter = chassis->x_set = 0.0f;
        }
    }
    __set_PRIMASK(irq);
}

float vel_acc[2]; 
uint32_t OBSERVE_TIME=3;//任务周期是3ms															 
void 	Observe_task(void)
{
	while(INS.ins_flag==0)
	{//等待加速度收敛
	  osDelay(1);	
	}
	static float wr,wl=0.0f;
	static float vrb,vlb=0.0f;
	static float aver_v=0.0f;
		
  static float vrb_1,vlb_1=0.0f;

	xvEstimateKF_Init(&vaEstimateKF);

  First_Kalman_Init(&v_FKfilter,0.001,0.05,1,1);
	
  while(1)
	{
    wr= chassis_move.wheel_motor[0].para.Speed_rads+INS.Gyro[0]-right.d_alpha;//右边驱动轮转子相对大地角速度，这里定义的是顺时针为正
		vrb=wr*0.0675f-right.L0*right.d_theta*arm_cos_f32(right.theta)-right.d_L0*arm_sin_f32(right.theta);//机体b系的速度
		
		wl= chassis_move.wheel_motor[1].para.Speed_rads-INS.Gyro[0]+left.d_alpha;//左边驱动轮转子相对大地角速度，这里定义的是顺时针为正
		vlb=wl*0.0675f+left.L0*left.d_theta*arm_cos_f32(left.theta)+left.d_L0*arm_sin_f32(left.theta);//机体b系的速度
		
		aver_v=(vrb-vlb)/2.0f;//取平均
    chassis_observer_debug.forward_acceleration = Chassis_ForwardAcceleration(&INS);
    xvEstimateKF_Update(&vaEstimateKF, chassis_observer_debug.forward_acceleration, aver_v);
    Chassis_VelocityFeedback_Update(&chassis_move, aver_v, vel_acc[0],
                                   (float)OBSERVE_TIME/1000.0f);
    
    Chassis_PositionHold_Update(&chassis_move, aver_v, (float)OBSERVE_TIME/1000.0f);
    

    chassis_move.v_filter_test=aver_v;
    chassis_move.x_filter_test=chassis_move.x_filter_test+chassis_move.v_filter_test*((float)OBSERVE_TIME/1000.0f);

	//如果想直接用轮子速度，不做融合的话可以这样
	//chassis_move.v_filter_test=(chassis_move.wheel_motor[0].para.Speed_rads-chassis_move.wheel_motor[1].para.Speed_rads)*(0.0675f)/2.0f;//轮子半径，电机反馈角速度乘半径得到线速度

		osDelay(OBSERVE_TIME);
	}
}

void xvEstimateKF_Init(KalmanFilter_t *EstimateKF)
{
    Kalman_Filter_Init(EstimateKF, 2, 0, 2);	// 状态向量2维 没有控制量 测量向量2维
	
		memcpy(EstimateKF->F_data, vaEstimateKF_F, sizeof(vaEstimateKF_F));
    memcpy(EstimateKF->P_data, vaEstimateKF_P, sizeof(vaEstimateKF_P));
    memcpy(EstimateKF->Q_data, vaEstimateKF_Q, sizeof(vaEstimateKF_Q));
    memcpy(EstimateKF->R_data, vaEstimateKF_R, sizeof(vaEstimateKF_R));
    memcpy(EstimateKF->H_data, vaEstimateKF_H, sizeof(vaEstimateKF_H));

}

void xvEstimateKF_Update(KalmanFilter_t *EstimateKF ,float acc,float vel)
{   	
    //卡尔曼滤波器测量值更新
    EstimateKF->MeasuredVector[0] =	vel;//测量速度
    EstimateKF->MeasuredVector[1] = acc;//测量加速度
    		
    //卡尔曼滤波器更新函数
    Kalman_Filter_Update(EstimateKF);

    // 提取估计值
    for (uint8_t i = 0; i < 2; i++)
    {
      vel_acc[i] = EstimateKF->FilteredValue[i];
    }
}

