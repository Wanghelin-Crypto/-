#include <float.h>
#include "gimbal_behaviour.h"
#include "control_port.h"
#include "gimbal_task.h"
#include "arm_math.h"
#include "bsp_buzzer.h"
#include "user_lib.h"
#include "IMU_task.h"
#include "CAN_receive.h"
#include "macro_typedef.h"
#include "AutoGimbal.h"
#include "IMU.h"//陀螺仪文件
#include "sign_gengerator.h"
#include "slidingmodec.h"
LowPassFilter_t Mouse_yaw_Filter,Mouse_pitch_Filter,yaw_speed_filter,pitch_speed_filter;
Gimbal_s gimbal_direct;
GimbalYawHome_t gimbal_yaw_home;
GimbalDmArm_t gimbal_dm_arm;
GimbalYawHold_t gimbal_yaw_hold;
PID_t gimbal_direct_pid,DM_4310_pid;
SMC yaw_smc;
extern visionDataStu_t visionDataStu;
extern Keyboard_Data keyboard_data;

void GimbalInit(void) 
{
	 gimbal_direct.rc = get_remote_control_point(); 
	 gimbal_direct.reference.pitch=0;
   gimbal_direct.reference.yaw=0;
	 gimbal_direct.feedback_pos.pitch=0;
   gimbal_direct.feedback_pos.yaw=0;
	 gimbal_direct.feedback_vel.pitch=0;
   gimbal_direct.feedback_vel.yaw=0;
	 gimbal_direct.upper_limit.pitch=GIMBAL_UPPER_LIMIT_PITCH;//rad  pitch的上下限制
   gimbal_direct.lower_limit.pitch=GIMBAL_LOWER_LIMIT_PITCH;
	   //step3 PID数据清零，设置PID参数
   const static fp32 gimbal_yaw_angle[3]={KP_GIMBAL_YAW_ANGLE,KI_GIMBAL_YAW_ANGLE,KD_GIMBAL_YAW_ANGLE};
   const static fp32 gimbal_yaw_velocity[3]={KP_GIMBAL_YAW_VELOCITY,KI_GIMBAL_YAW_VELOCITY,KD_GIMBAL_YAW_VELOCITY};
   
	 const static fp32 gimbal_4310_angle[3]={KP_GIMBAL_YAW_ANGLE_4310,KI_GIMBAL_YAW_ANGLE_4310,KD_GIMBAL_YAW_ANGLE_4310};
   const static fp32 gimbal_4310_velocity[3]={KP_GIMBAL_YAW_VELOCITY_4310,KI_GIMBAL_YAW_VELOCITY_4310,KD_GIMBAL_YAW_VELOCITY_4310};
	 
	 const static fp32 gimbal_pitch_angle[3]={KP_GIMBAL_PITCH_ANGLE,KI_GIMBAL_PITCH_ANGLE,KD_GIMBAL_PITCH_ANGLE};
   const static fp32 gimbal_pitch_velocity[3]={KP_GIMBAL_PITCH_VELOCITY,KI_GIMBAL_PITCH_VELOCITY,KD_GIMBAL_PITCH_VELOCITY};
	 
	 PID_init(&gimbal_direct_pid.yaw_angle,PID_POSITION,gimbal_yaw_angle,MAX_OUT_GIMBAL_YAW_ANGLE,MAX_IOUT_GIMBAL_YAW_ANGLE);
   PID_init(&gimbal_direct_pid.yaw_velocity,PID_POSITION,gimbal_yaw_velocity,MAX_OUT_GIMBAL_YAW_VELOCITY,MAX_IOUT_GIMBAL_YAW_VELOCITY);
	 
	 PID_init(&DM_4310_pid.yaw_angle,PID_POSITION,gimbal_4310_angle,MAX_OUT_GIMBAL_YAW_ANGLE_4310,MAX_IOUT_GIMBAL_YAW_ANGLE_4310);
   PID_init(&DM_4310_pid.yaw_velocity,PID_POSITION,gimbal_4310_velocity,MAX_OUT_GIMBAL_YAW_VELOCITY_4310,MAX_IOUT_GIMBAL_YAW_VELOCITY_4310);

   PID_init(&gimbal_direct_pid.pitch_angle,PID_POSITION,gimbal_pitch_angle,MAX_OUT_GIMBAL_PITCH_ANGLE,MAX_IOUT_GIMBAL_PITCH_ANGLE);
   PID_init(&gimbal_direct_pid.pitch_velocity,PID_POSITION,gimbal_pitch_velocity,MAX_OUT_GIMBAL_PITCH_VELOCITY,MAX_IOUT_GIMBAL_PITCH_VELOCITY);
	 
	 LowPassFilterInit(&Mouse_yaw_Filter,0.9);
	 LowPassFilterInit(&Mouse_pitch_Filter,0.9);
	 LowPassFilterInit(&yaw_speed_filter,0.9);
	 LowPassFilterInit(&pitch_speed_filter,0.9);



	 
SMC_Init(&yaw_smc, 5, 0.5, 0.005, 10, 0.8, 10);   //滑膜面参数C 增益K 控制死区单位是弧度   
	 
	 
   //step4 初始化电机
   MotorInit(&gimbal_direct.yaw,GIMBAL_DIRECT_YAW_ID,GIMBAL_DIRECT_YAW_CAN,GIMBAL_DIRECT_YAW_MOTOR_TYPE,GIMBAL_DIRECT_YAW_DIRECTION,1,DM_MODE_MIT);
   MotorInit(&gimbal_direct.pitch,GIMBAL_DIRECT_PITCH_ID,GIMBAL_DIRECT_PITCH_CAN,GIMBAL_DIRECT_PITCH_MOTOR_TYPE,GIMBAL_DIRECT_PITCH_DIRECTION,1,DM_MODE_MIT);

	 
	 DmEnable(&gimbal_direct.yaw);
	 DmEnable(&gimbal_direct.pitch);

	 
	 
	 //step6 模式设置初始化
   gimbal_direct.mode=GIMBAL_ZERO_FORCE;
   gimbal_direct.last_mode = GIMBAL_ZERO_FORCE;
	 
	 
	 
	 
}


void GimbalSetMode(void)
{
    ControlPortPoll();
    gimbal_direct.last_mode=gimbal_direct.mode;
    gimbal_direct.mode=control_selector.command.enabled?GIMBAL_HAND:GIMBAL_ZERO_FORCE;
}

/**
 * @brief          更新状态量
 * @param[in]      none
 * @retval         none
 */
void GimbalObserver(void) 
{
	//电机相关数据更新
  GetMotorMeasure(&gimbal_direct.yaw);
  GetMotorMeasure(&gimbal_direct.pitch); 
	
	//IMU相关数据更新
	
	gimbal_direct.feedback_pos.pitch=GetImuAngle(AX_ROLL);
  gimbal_direct.feedback_pos.yaw=GetImuAngle(AX_YAW);
	gimbal_direct.feedback_pos.roll=GetImuAngle(AX_PITCH);
  
  gimbal_direct.feedback_vel.pitch=GetImuVelocity(AX_ROLL);
  gimbal_direct.feedback_vel.yaw=GetImuVelocity(AX_YAW);

	
	gimbal_direct.duration = xTaskGetTickCount() - gimbal_direct.last_time;
  gimbal_direct.last_time = xTaskGetTickCount();
	
	if(gimbal_direct.yaw.fdb.state==0||gimbal_direct.pitch.fdb.state==0)
	{
	 DmEnable(&gimbal_direct.yaw);
	 osDelay(1);
	 DmEnable(&gimbal_direct.pitch);
	 osDelay(1);
	 DmEnable(&gimbal_direct.yaw);
	 osDelay(1);
	 DmEnable(&gimbal_direct.pitch);
	 osDelay(1);
	}
	
}


/**
 * @brief          更新目标量
 * @param[in]      none
 * @retval         none
 */
void GimbalReference(void)
{
    /* The proven pitch helper owns the reference for both input sources. */
}
/*-------------------- Console --------------------*/
 bool is_small_spin_mode = false;
/**
 * @brief          计算控制量
 * @param[in]      none
 * @retval         none
 */
/* Local physical-RC pitch controller. The original CAN and enable path is intact. */
GimbalPitchRc_t gimbal_pitch_rc;

static float PitchRcClamp(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float PitchRcApproach(float from, float to, float step)
{
    return from + PitchRcClamp(to - from, -step, step);
}

static void GimbalPitchRcReset(void)
{
    if (gimbal_pitch_rc.active) PID_clear(&gimbal_direct_pid.pitch_velocity);
    gimbal_pitch_rc.active = 0;
    gimbal_pitch_rc.homing = 0;
    gimbal_pitch_rc.limited = 0;
    gimbal_pitch_rc.stick_active = 0;
    gimbal_pitch_rc.ready_ms = 0;
    gimbal_pitch_rc.brake_ms = 0;
    gimbal_pitch_rc.home_elapsed_ms = 0;
    gimbal_pitch_rc.manual_ready = 0;
    gimbal_pitch_rc.home_settle_ms = 0;
    gimbal_pitch_rc.target_rate = 0.0f;
    gimbal_pitch_rc.integral_torque = 0.0f;
    gimbal_pitch_rc.support_torque = 0.0f;
    gimbal_pitch_rc.torque = 0.0f;
    gimbal_direct.pitch.set.vel = 0.0f;
    gimbal_direct.pitch.set.tor = 0.0f;
    /* Only completed or explicitly cancelled homing suppresses the next attempt. */
}

static void GimbalPitchRcUpdate(const RC_ctrl_t *rc)
{
    float dt, angle, speed, lower, upper, stick, wanted_rate, proposed, old_target;
    float velocity, error_v, feedback, candidate_i, requested, applied;
    float ax = GetImuAccel(AX_X), ay = GetImuAccel(AX_Y), az = GetImuAccel(AX_Z);
    float gravity_squared = ax * ax + ay * ay + az * az;
    int channel = rc->rc.ch[3];
    int magnitude = channel >= 0 ? channel : -channel;
    int stopped = switch_is_down(rc->rc.s[CONTROL_LEFT_SWITCH]);
    int released;
    int was_stick_active = gimbal_pitch_rc.stick_active;

    angle = gimbal_direct.pitch.direction *
            (gimbal_direct.feedback_pos.pitch - PITCH_RC_LEVEL_RAW_RAD);
    speed = gimbal_direct.pitch.direction * gimbal_direct.feedback_vel.pitch;
    /* Require near-gravity acceleration while initializing. Once active, actual
     * motion can leave this range without invalidating fresh attitude/gyro data.
     * Non-finite acceleration is always invalid; transport freshness is checked
     * by GimbalConsole before this function. */
    if (!(angle >= -6.4f && angle <= 6.4f) || !(speed >= -100.0f && speed <= 100.0f) ||
        !(gravity_squared >= 0.0f && gravity_squared <= FLT_MAX) ||
        (!gimbal_pitch_rc.active &&
         !(gravity_squared >= 25.0f && gravity_squared <= 225.0f))) {
        gimbal_pitch_rc.imu_ready = 0;
        GimbalPitchRcReset();
        return;
    }
    gimbal_pitch_rc.angle_rad = angle;
    gimbal_pitch_rc.angle_deg = angle * PITCH_RC_UP_SIGN * 57.2957795f;
    dt = PitchRcClamp((float)gimbal_direct.duration * 0.001f, 0.0f, 0.01f);
    if (stopped) {
        GimbalPitchRcReset();
        return;
    }
    if (gimbal_pitch_rc.home_failed) { GimbalPitchRcReset(); return; }
    if (!gimbal_pitch_rc.active) {
        if (!gimbal_pitch_rc.imu_ready) {
            gimbal_pitch_rc.ready_ms += (uint32_t)(dt * 1000.0f + 0.5f);
            if (gimbal_pitch_rc.ready_ms < PITCH_RC_IMU_SETTLE_MS) {
                gimbal_direct.pitch.set.vel = 0.0f;
                gimbal_direct.pitch.set.tor = 0.0f;
                return;
            }
            gimbal_pitch_rc.imu_ready = 1;
        }
        PID_clear(&gimbal_direct_pid.pitch_velocity);
        gimbal_pitch_rc.active = 1;
        gimbal_pitch_rc.activation_count++;
        gimbal_pitch_rc.homing = !gimbal_pitch_rc.home_complete;
        gimbal_pitch_rc.home_started = 1;
        gimbal_pitch_rc.target_rad = angle;
        gimbal_pitch_rc.target_rate = 0.0f;
        gimbal_pitch_rc.filtered_speed = speed;
    }
    lower = PITCH_RC_UP_SIGN > 0.0f ? -PITCH_RC_MAX_DOWN_RAD : -PITCH_RC_MAX_UP_RAD;
    upper = PITCH_RC_UP_SIGN > 0.0f ? PITCH_RC_MAX_UP_RAD : PITCH_RC_MAX_DOWN_RAD;
    gimbal_pitch_rc.filtered_speed += dt / (PITCH_RC_GYRO_FILTER_TAU + dt) *
                                     (speed - gimbal_pitch_rc.filtered_speed);

    if (gimbal_pitch_rc.homing) {
        gimbal_pitch_rc.home_elapsed_ms += (uint32_t)(dt * 1000.0f + 0.5f);
        if (gimbal_pitch_rc.home_elapsed_ms >= CONTROL_HOME_TIMEOUT_MS) {
            gimbal_pitch_rc.home_failed=1; GimbalPitchRcReset(); return;
        }
        /* Homing cannot be cancelled by a held stick or mouse movement. */
        channel=0; magnitude=0;
    } else if (!gimbal_pitch_rc.manual_ready) {
        if (magnitude <= PITCH_RC_STICK_EXIT) gimbal_pitch_rc.manual_ready=1;
        channel=0; magnitude=0;
    }
    if (magnitude > PITCH_RC_STICK_ENTER) gimbal_pitch_rc.stick_active = 1;
    else if (magnitude <= PITCH_RC_STICK_EXIT) gimbal_pitch_rc.stick_active = 0;
    released = was_stick_active && !gimbal_pitch_rc.stick_active;
    stick = 0.0f;
    if (gimbal_pitch_rc.stick_active) {
        channel = channel > 660 ? 660 : (channel < -660 ? -660 : channel);
        stick = (channel > 0 ? channel - PITCH_RC_STICK_EXIT : channel + PITCH_RC_STICK_EXIT) /
                (float)(660 - PITCH_RC_STICK_EXIT);
        /* Homing finishes from measured position only. */
    }
    if (released) {
        /* Lock the measured release position; never integrate a deceleration tail.
         * Torque slew and measured velocity damping handle physical braking. */
        gimbal_pitch_rc.target_rad = PitchRcClamp(angle, lower, upper);
        gimbal_pitch_rc.target_rate = 0.0f;
        gimbal_pitch_rc.brake_ms = PITCH_RC_BRAKE_MS;
    }
    old_target = gimbal_pitch_rc.target_rad;
    wanted_rate = gimbal_pitch_rc.homing ?
        PitchRcClamp(-PITCH_RC_HOME_APPROACH_KP * old_target, -PITCH_RC_HOME_RATE, PITCH_RC_HOME_RATE) :
        stick * PITCH_RC_STICK_RATE;
    /* Brake before either endpoint instead of clipping a full-speed reference. */
    wanted_rate = PitchRcClamp(wanted_rate,
        -8.0f * PitchRcClamp(old_target - lower, 0.0f, PITCH_RC_TARGET_LEAD),
         8.0f * PitchRcClamp(upper - old_target, 0.0f, PITCH_RC_TARGET_LEAD));
    /* Decelerate as tracking margin runs out, without bang-bang target freezing. */
    wanted_rate = PitchRcClamp(wanted_rate,
        -8.0f * PitchRcClamp(old_target - angle + PITCH_RC_TARGET_LEAD, 0.0f, PITCH_RC_TARGET_LEAD),
         8.0f * PitchRcClamp(angle + PITCH_RC_TARGET_LEAD - old_target, 0.0f, PITCH_RC_TARGET_LEAD));
    gimbal_pitch_rc.target_rate = PitchRcApproach(gimbal_pitch_rc.target_rate, wanted_rate,
                                                 PITCH_RC_TARGET_ACCEL * dt);
    proposed = old_target + gimbal_pitch_rc.target_rate * dt;
    /* Start poses outside limits recover gradually, never snap to an endpoint. */
    proposed = PitchRcClamp(proposed, old_target < lower ? old_target : lower,
                                      old_target > upper ? old_target : upper);
    if (gimbal_pitch_rc.homing && old_target * proposed <= 0.0f) proposed = 0.0f;
    if (gimbal_pitch_rc.homing && proposed >= -0.0001f && proposed <= 0.0001f) {
        proposed = 0.0f;
    }
    gimbal_pitch_rc.target_rad = proposed;
    if (dt > 0.0f) gimbal_pitch_rc.target_rate = (proposed - old_target) / dt;
    if (gimbal_pitch_rc.homing && proposed == 0.0f) {
        gimbal_pitch_rc.target_rate = 0.0f;
        if (angle >= -PITCH_RC_HOME_TOLERANCE && angle <= PITCH_RC_HOME_TOLERANCE &&
            speed >= -0.05f && speed <= 0.05f)
            gimbal_pitch_rc.home_settle_ms += (uint32_t)(dt * 1000.0f + 0.5f);
        else gimbal_pitch_rc.home_settle_ms = 0;
        if (gimbal_pitch_rc.home_settle_ms >= PITCH_RC_HOME_SETTLE_MS) {
            gimbal_pitch_rc.home_complete = 1;
            gimbal_pitch_rc.homing = 0;
        }
    }
    gimbal_pitch_rc.target_deg = proposed * PITCH_RC_UP_SIGN * 57.2957795f;
    gimbal_direct.reference.pitch = proposed + gimbal_direct.pitch.direction * PITCH_RC_LEVEL_RAW_RAD;

    velocity = PitchRcClamp(gimbal_pitch_rc.target_rate + PITCH_RC_POSITION_KP * (proposed - angle),
                             -PITCH_RC_SPEED_LIMIT, PITCH_RC_SPEED_LIMIT);
    error_v = velocity - gimbal_pitch_rc.filtered_speed;
    feedback = PITCH_RC_SPEED_KP * error_v;
    if (gimbal_pitch_rc.brake_ms)
        feedback -= PITCH_RC_BRAKE_DAMPING * gimbal_pitch_rc.filtered_speed;
    gimbal_direct.pitch.set.vel = velocity;
    /* Build support slowly; the final faster torque slew also bounds feedback
     * spikes and release/reversal steps. Its saturation participates in anti-windup. */
    gimbal_pitch_rc.gravity_torque = PITCH_RC_GRAVITY_LEVEL_TORQUE *
        arm_cos_f32(PitchRcClamp(angle, -1.570796327f, 1.570796327f));
    gimbal_pitch_rc.support_torque = PitchRcApproach(gimbal_pitch_rc.support_torque,
        gimbal_pitch_rc.gravity_torque, PITCH_RC_SUPPORT_RAMP * dt);
    candidate_i = PitchRcClamp(gimbal_pitch_rc.integral_torque + (gimbal_pitch_rc.homing ? PITCH_RC_HOME_SPEED_KI : PITCH_RC_SPEED_KI) * error_v * dt,
                               -PITCH_RC_INTEGRAL_LIMIT, PITCH_RC_INTEGRAL_LIMIT);
    if (gimbal_pitch_rc.brake_ms) {
        uint32_t elapsed_ms = (uint32_t)(dt * 1000.0f + 0.5f);
        gimbal_pitch_rc.brake_ms = gimbal_pitch_rc.brake_ms > elapsed_ms ?
                                  gimbal_pitch_rc.brake_ms - elapsed_ms : 0;
        candidate_i = gimbal_pitch_rc.integral_torque;
    }
    requested = feedback + gimbal_pitch_rc.support_torque + candidate_i;
    applied = PitchRcClamp(requested, DM_T_MIN, DM_T_MAX);
    applied = PitchRcApproach(gimbal_pitch_rc.torque, applied, PITCH_RC_TORQUE_SLEW * dt);
    if ((requested - applied) * (candidate_i - gimbal_pitch_rc.integral_torque) <= 0.0f)
        gimbal_pitch_rc.integral_torque = candidate_i;
    else {
        requested = feedback + gimbal_pitch_rc.support_torque + gimbal_pitch_rc.integral_torque;
        applied = PitchRcClamp(requested, DM_T_MIN, DM_T_MAX);
        applied = PitchRcApproach(gimbal_pitch_rc.torque, applied, PITCH_RC_TORQUE_SLEW * dt);
    }
    gimbal_pitch_rc.limited = (requested > DM_T_MAX || requested < DM_T_MIN ||
        candidate_i >= PITCH_RC_INTEGRAL_LIMIT || candidate_i <= -PITCH_RC_INTEGRAL_LIMIT);
    gimbal_pitch_rc.torque = applied;
    gimbal_direct.pitch.set.tor = applied;
}

/* One forward alignment per boot. Encoder zero is shared with the chassis
 * relative-heading packet. A stop interrupts the attempt, never marks it done. */
/* World-heading hold uses the moving C-board IMU, not chassis-relative encoder.
 * A centered stick preserves one captured heading until the next stick release.
 * Stop/rearm captures the new pose; it never recalls a pre-stop heading. */
static void GimbalYawHoldReset(void)
{
    gimbal_yaw_hold.active=0;
    gimbal_yaw_hold.stick_active=0;
    gimbal_yaw_hold.rate=0;
    gimbal_yaw_hold.integral_torque=0;
    gimbal_yaw_hold.torque=0;
    gimbal_yaw_hold.error_rad=0;
}

static void GimbalYawHoldUpdate(int channel,float dt)
{
    float angle=gimbal_direct.feedback_pos.yaw;
    int magnitude=channel>=0?channel:-channel;
    int was_stick_active=gimbal_yaw_hold.stick_active;
    if(!gimbal_yaw_hold.active) {
        gimbal_yaw_hold.active=1;
        gimbal_yaw_hold.target_rad=angle;
        gimbal_yaw_hold.rate=0;
        gimbal_yaw_hold.integral_torque=0;
        gimbal_yaw_hold.torque=gimbal_direct.yaw.set.tor;
    }
    if(magnitude>YAW_HOLD_STICK_ENTER)gimbal_yaw_hold.stick_active=1;
    else if(magnitude<=YAW_HOLD_STICK_EXIT)gimbal_yaw_hold.stick_active=0;
    if(gimbal_yaw_hold.stick_active || was_stick_active)gimbal_yaw_hold.target_rad=angle;
    if(was_stick_active!=gimbal_yaw_hold.stick_active) {
        gimbal_yaw_hold.integral_torque=0;
        if(!gimbal_yaw_hold.stick_active)gimbal_yaw_hold.rate=0;
    }
    gimbal_yaw_hold.angle_rad=angle;
    gimbal_yaw_hold.error_rad=ControlWrap(gimbal_yaw_hold.target_rad-angle);
    float wanted=gimbal_yaw_hold.stick_active?
        PitchRcClamp((float)channel/660.0f,-1,1)*YAW_HOLD_STICK_RATE:
        PitchRcClamp(YAW_HOLD_POSITION_KP*gimbal_yaw_hold.error_rad,-YAW_HOLD_CORRECT_RATE,YAW_HOLD_CORRECT_RATE);
    gimbal_yaw_hold.rate=PitchRcApproach(gimbal_yaw_hold.rate,wanted,YAW_HOLD_ACCEL*dt);
    float speed_error=gimbal_direct.yaw.direction*(gimbal_yaw_hold.rate-gimbal_direct.feedback_vel.yaw);
    float feedback=gimbal_direct.yaw.direction*PID_calc(&gimbal_direct_pid.yaw_velocity,
        gimbal_direct.feedback_vel.yaw,gimbal_yaw_hold.rate);
    float integral=PitchRcClamp(gimbal_yaw_hold.integral_torque+YAW_HOLD_SPEED_KI*speed_error*dt,
                               -YAW_HOLD_INTEGRAL_LIMIT,YAW_HOLD_INTEGRAL_LIMIT);
    float requested=feedback+integral;
    float applied=PitchRcClamp(requested,-YAW_HOLD_TORQUE_LIMIT,YAW_HOLD_TORQUE_LIMIT);
    applied=PitchRcApproach(gimbal_yaw_hold.torque,applied,YAW_HOLD_TORQUE_SLEW*dt);
    if((requested-applied)*(integral-gimbal_yaw_hold.integral_torque)<=0)
        gimbal_yaw_hold.integral_torque=integral;
    else {
        applied=PitchRcClamp(feedback+gimbal_yaw_hold.integral_torque,-YAW_HOLD_TORQUE_LIMIT,YAW_HOLD_TORQUE_LIMIT);
        applied=PitchRcApproach(gimbal_yaw_hold.torque,applied,YAW_HOLD_TORQUE_SLEW*dt);
    }
    gimbal_yaw_hold.torque=applied;
    gimbal_direct.yaw.set.vel=gimbal_yaw_hold.rate;
    gimbal_direct.yaw.set.tor=applied;
    gimbal_yaw_home.integral_torque=0;
    gimbal_yaw_home.handover=0;
    gimbal_yaw_home.torque=applied;
}

static void GimbalYawHomeReset(void)
{
    GimbalYawHoldReset();
    gimbal_yaw_home.active=0;
    gimbal_yaw_home.elapsed_ms=0;
    gimbal_yaw_home.settle_ms=0;
    gimbal_yaw_home.rate=0;
    gimbal_yaw_home.torque=0;
    gimbal_yaw_home.manual_ready=0;
    gimbal_yaw_home.integral_torque=0;
    gimbal_yaw_home.handover=0;
}

static float GimbalYawHomeUpdate(float dt)
{
    float error=ControlWrap(CONTROL_YAW_ZERO_RAD-gimbal_direct.yaw.fdb.pos);
    float wanted=PitchRcClamp(YAW_HOME_POSITION_KP*error,-YAW_HOME_RATE,YAW_HOME_RATE);
    uint32_t ms=(uint32_t)(dt*1000.0f+0.5f);
    gimbal_yaw_home.error_rad=error;
    gimbal_yaw_home.active=1;
    if(!gimbal_yaw_home.complete)gimbal_yaw_home.elapsed_ms+=ms;
    if(gimbal_yaw_home.elapsed_ms>=YAW_HOME_TIMEOUT_MS) {
        gimbal_yaw_home.failed=1;
        return 0;
    }
    gimbal_yaw_home.rate+=PitchRcClamp(wanted-gimbal_yaw_home.rate,
                                      -YAW_HOME_ACCEL*dt,YAW_HOME_ACCEL*dt);
    if(error>=-YAW_HOME_TOLERANCE && error<=YAW_HOME_TOLERANCE &&
       gimbal_direct.yaw.fdb.vel>=-YAW_HOME_SETTLE_SPEED &&
       gimbal_direct.yaw.fdb.vel<=YAW_HOME_SETTLE_SPEED &&
       gimbal_yaw_home.rate>=-YAW_HOME_SETTLE_SPEED &&
       gimbal_yaw_home.rate<=YAW_HOME_SETTLE_SPEED)
        gimbal_yaw_home.settle_ms+=ms;
    else {
        gimbal_yaw_home.settle_ms=0;
        gimbal_yaw_home.complete=0;
    }
    if(gimbal_yaw_home.settle_ms>=YAW_HOME_SETTLE_MS) {
        gimbal_yaw_home.complete=1;
        gimbal_yaw_home.active=0;
        gimbal_yaw_home.handover=1;
    }
    return gimbal_direct.yaw.direction*gimbal_yaw_home.rate;
}

/* The legacy 0x30/0x31 feedback header aliases enabled and disabled states.
 * Reissue FC after operator arming, with zero torque throughout the bounded
 * sequence. This confirms submission timing, not independent drive readiness. */
static void GimbalDmArmReset(void)
{
    gimbal_dm_arm.ready=0;
    gimbal_dm_arm.rounds=0;
    gimbal_dm_arm.failed=0;
    gimbal_dm_arm.elapsed_ms=0;
    gimbal_dm_arm.last_send_ms=0;
}
static int GimbalDmArmUpdate(void)
{
    if(gimbal_dm_arm.ready)return 1;
    gimbal_dm_arm.elapsed_ms+=gimbal_direct.duration;
    if(gimbal_dm_arm.elapsed_ms>=1000U) {
        gimbal_dm_arm.failed=1;
        return 0;
    }
    if(gimbal_dm_arm.rounds<3U &&
       (!gimbal_dm_arm.rounds || gimbal_dm_arm.elapsed_ms-gimbal_dm_arm.last_send_ms>=20U)) {
        uint32_t irq=__get_PRIMASK();
        __disable_irq();
        /* CAN1 submissions are owned by this task; reserve two free slots. */
        if(HAL_CAN_GetTxMailboxesFreeLevel(&hcan1)>=2U &&
           hcan1.State==HAL_CAN_STATE_LISTENING) {
            DmEnable(&gimbal_direct.yaw);
            DmEnable(&gimbal_direct.pitch);
            gimbal_dm_arm.rounds++;
            gimbal_dm_arm.last_send_ms=gimbal_dm_arm.elapsed_ms;
        }
        __set_PRIMASK(irq);
    }
    if(gimbal_dm_arm.rounds>=3U && gimbal_dm_arm.elapsed_ms-gimbal_dm_arm.last_send_ms>=20U)
        gimbal_dm_arm.ready=1;
    return gimbal_dm_arm.ready;
}

void GimbalConsole(void)
{
    RC_ctrl_t input={0};
    ControlCommand *command=&control_selector.command;
    static uint32_t last_epoch;
    uint32_t blocked=CONTROL_BLOCK_RUN;
    control_gimbal_ready=0;
    control_diagnostics.loop_ms=gimbal_direct.duration;
    if(last_epoch!=command->epoch) {
        GimbalPitchRcReset(); GimbalYawHomeReset(); GimbalDmArmReset(); PID_clear(&gimbal_direct_pid.yaw_velocity);
        last_epoch=command->epoch;
    }
    if(!command->enabled) {
        gimbal_pitch_rc.home_failed=0; gimbal_yaw_home.failed=0; GimbalYawHomeReset(); GimbalDmArmReset();
        GimbalPitchRcReset(); PID_clear(&gimbal_direct_pid.yaw_velocity);
        gimbal_direct.yaw.set.vel=0; gimbal_direct.yaw.set.tor=0;
        return;
    }
    if(!ControlImuFresh())blocked=CONTROL_BLOCK_IMU_STALE;
    else if(gimbal_direct.yaw.offline)blocked=CONTROL_BLOCK_YAW_OFFLINE;
    else if(gimbal_direct.pitch.offline)blocked=CONTROL_BLOCK_PITCH_OFFLINE;
    else if(!ControlDmFeedbackReady(gimbal_direct.yaw.can,gimbal_direct.yaw.id,gimbal_direct.yaw.fdb.state) ||
            !ControlDmFeedbackReady(gimbal_direct.pitch.can,gimbal_direct.pitch.id,gimbal_direct.pitch.fdb.state))
        blocked=((gimbal_direct.yaw.fdb.state>1 && !ControlDmFeedbackReady(gimbal_direct.yaw.can,gimbal_direct.yaw.id,gimbal_direct.yaw.fdb.state)) ||
                 (gimbal_direct.pitch.fdb.state>1 && !ControlDmFeedbackReady(gimbal_direct.pitch.can,gimbal_direct.pitch.id,gimbal_direct.pitch.fdb.state)))?
                CONTROL_BLOCK_DM_FAULT:CONTROL_BLOCK_DM_DISABLED;
    else if(gimbal_direct.duration>20U)blocked=CONTROL_BLOCK_LOOP_GAP;
    else if(!(gimbal_direct.yaw.fdb.pos>=-3.15f && gimbal_direct.yaw.fdb.pos<=3.15f) ||
            !(gimbal_direct.yaw.fdb.vel>=-100 && gimbal_direct.yaw.fdb.vel<=100))
        blocked=CONTROL_BLOCK_YAW_INVALID;
    else if(!(gimbal_direct.feedback_vel.yaw>=-100 && gimbal_direct.feedback_vel.yaw<=100) ||
            !(gimbal_direct.feedback_pos.yaw>=-6.4f && gimbal_direct.feedback_pos.yaw<=6.4f))blocked=CONTROL_BLOCK_IMU_INVALID;
    if(blocked!=CONTROL_BLOCK_RUN) {
        control_diagnostics.block_reason=blocked;
        if(gimbal_pitch_rc.active) {
            control_diagnostics.latched_fault=blocked;
            ControlDisarm(&control_selector);
        }
        gimbal_pitch_rc.imu_ready=0; GimbalPitchRcReset(); GimbalYawHomeReset(); GimbalDmArmReset();
        PID_clear(&gimbal_direct_pid.yaw_velocity);
        gimbal_direct.yaw.set.vel=0; gimbal_direct.yaw.set.tor=0;
        return;
    }
    if(!GimbalDmArmUpdate()) {
        GimbalPitchRcReset(); GimbalYawHomeReset();
        PID_clear(&gimbal_direct_pid.yaw_velocity);
        gimbal_direct.yaw.set.vel=gimbal_direct.yaw.set.tor=0;
        control_diagnostics.block_reason=CONTROL_BLOCK_DM_ARMING;
        if(gimbal_dm_arm.failed) {
            ControlDisarm(&control_selector);
            control_diagnostics.block_reason=CONTROL_BLOCK_DM_ARM_TIMEOUT;
            control_diagnostics.latched_fault=CONTROL_BLOCK_DM_ARM_TIMEOUT;
        }
        return;
    }
    input.rc.s[CONTROL_LEFT_SWITCH]=RC_SW_MID;
    input.rc.ch[3]=gimbal_yaw_home.complete && gimbal_yaw_home.manual_ready ? command->pitch : 0;
    GimbalPitchRcUpdate(&input);
    if(!gimbal_pitch_rc.active) {
        GimbalYawHomeReset();
        if(gimbal_pitch_rc.home_failed) { ControlDisarm(&control_selector); control_diagnostics.latched_fault=CONTROL_BLOCK_HOME_TIMEOUT; }
        control_diagnostics.block_reason=gimbal_pitch_rc.home_failed?CONTROL_BLOCK_HOME_TIMEOUT:
            gimbal_pitch_rc.ready_ms?CONTROL_BLOCK_IMU_SETTLE:CONTROL_BLOCK_IMU_INVALID;
        gimbal_direct.yaw.set.vel=0;gimbal_direct.yaw.set.tor=0;return;
    }
    float dt=PitchRcClamp((float)gimbal_direct.duration*0.001f,0.0f,0.01f);
    float yaw_rate=0;
    uint8_t aligning=0;
    /* Both axes start after the same IMU-ready barrier. Continue correcting
     * an early-arriving yaw axis while pitch is still homing. No manual,
     * chassis or shooter commands are released until BOTH axes arrive. */
    if(!gimbal_yaw_home.complete || !gimbal_pitch_rc.home_complete || gimbal_pitch_rc.homing) {
        aligning=1;
        yaw_rate=GimbalYawHomeUpdate(dt);
        if(gimbal_yaw_home.failed) {
            ControlDisarm(&control_selector);
            GimbalPitchRcReset(); GimbalYawHomeReset();
            PID_clear(&gimbal_direct_pid.yaw_velocity);
            gimbal_direct.yaw.set.vel=gimbal_direct.yaw.set.tor=0;
            control_diagnostics.block_reason=CONTROL_BLOCK_YAW_HOME_TIMEOUT;
            control_diagnostics.latched_fault=CONTROL_BLOCK_YAW_HOME_TIMEOUT;
            return;
        }
        control_diagnostics.block_reason=gimbal_pitch_rc.homing?CONTROL_BLOCK_HOMING:CONTROL_BLOCK_YAW_HOMING;
    } else {
        if(!gimbal_yaw_home.manual_ready && command->yaw>=-30 && command->yaw<=30 &&
           command->pitch>=-18 && command->pitch<=18) {
            gimbal_yaw_home.manual_ready=1;
            PID_clear(&gimbal_direct_pid.yaw_velocity);
        }
        control_gimbal_ready=gimbal_yaw_home.manual_ready;
        control_diagnostics.block_reason=control_gimbal_ready?CONTROL_BLOCK_RUN:CONTROL_BLOCK_WAIT_STICK_CENTER;
        if(control_gimbal_ready) {
            GimbalYawHoldUpdate(command->yaw,dt);
            return;
        }
    }
    gimbal_direct.yaw.set.vel=yaw_rate;
    /* Encoder velocity is chassis-relative and unaffected by C-board tilt
     * during simultaneous pitch motion. World-heading hold keeps its IMU loop. */
    float yaw_feedback=aligning?gimbal_direct.yaw.direction*gimbal_direct.yaw.fdb.vel:
                               gimbal_direct.feedback_vel.yaw;
    float torque=gimbal_direct.yaw.direction*PID_calc(&gimbal_direct_pid.yaw_velocity,
        yaw_feedback,yaw_rate);
    if(aligning) {
        /* A proportional-only speed loop stalls near zero against friction.
         * Integrate the motor-frame speed error only during initial homing.
         * Conditional integration avoids winding up at the torque limit. */
        float speed_error=gimbal_direct.yaw.direction*(yaw_rate-yaw_feedback);
        float integral=PitchRcClamp(gimbal_yaw_home.integral_torque+
            YAW_HOME_SPEED_KI*speed_error*dt,-YAW_HOME_INTEGRAL_LIMIT,YAW_HOME_INTEGRAL_LIMIT);
        float requested=torque+integral;
        if((requested<=YAW_HOME_TORQUE_LIMIT || speed_error<0) &&
           (requested>=-YAW_HOME_TORQUE_LIMIT || speed_error>0))
            gimbal_yaw_home.integral_torque=integral;
        torque=PitchRcClamp(torque+gimbal_yaw_home.integral_torque,
                           -YAW_HOME_TORQUE_LIMIT,YAW_HOME_TORQUE_LIMIT);
    } else gimbal_yaw_home.integral_torque=0;
    if(aligning || gimbal_yaw_home.handover) {
        float requested=torque;
        torque=gimbal_yaw_home.torque+PitchRcClamp(requested-gimbal_yaw_home.torque,
                -YAW_HOME_TORQUE_SLEW*dt,YAW_HOME_TORQUE_SLEW*dt);
        if(!aligning && fabsf(requested-torque)<0.00001f)gimbal_yaw_home.handover=0;
    }
    gimbal_yaw_home.torque=torque;
    gimbal_direct.yaw.set.tor=torque;
}
/*-------------------- Cmd --------------------*/
void C_communication_M();//C板传输给妙板的数据

/**
 * @brief          发送控制量
 * @param[in]      none
 * @retval         none
 */
void GimbalSendCmd(void) 
{

        /* Purge pending movement immediately when the controller stops. */
        CanTxBeginCycle(!control_selector.command.enabled || !gimbal_pitch_rc.active);
		DmMitCtrl(&gimbal_direct.yaw,0,0);
		DmMitCtrl(&gimbal_direct.pitch,0,0);
		AutoGimbal_Heartbeat_Check();
	  C_communication_M();
}
uint8_t motor_offfline=0;
void C_communication_M(void)
{
    ControlPortSend();
}



