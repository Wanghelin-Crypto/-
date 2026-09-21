#include "shoot_fric_trigger.h"
#include "control_port.h"
#include "shoot_task.h"
#include "CAN_receive.h"
#include "AutoGimbal.h"
#include "remote_control.h"
#include "gimbal_behaviour.h"
extern visionDataStu_t visionDataStu;
extern Keyboard_Data keyboard_data;
extern MTOC_message_t mtoc_mzesasge;
extern Gimbal_s gimbal_direct;

Shoot_s SHOOT = {
  .mode = LOAD_STOP,
  .state = FRIC_NOT_READY,
  .fric_flag = 0,
  .move_flag = 0,
  .ecd_count = 0,
  .shoot_flag = 0,
  .heat = 0,
  .heat_limit = 0,
};

fp32 TRIGGER_SPEED=400.0f;  
//fp32 TRIGGER_SPEED=450.0f; 

uint8_t fric_ui;
fp32 delta;
void ShootInit(void) 
{ 
  //获取遥控器指针
  SHOOT.rc = get_remote_control_point(); 

  //摩擦轮相关
  MotorInit(&SHOOT.fric_motor[0],FRIC_MOTOR_R_ID, FRIC_MOTOR_R_CAN, FRIC_MOTOR_TYPE, 1, 1.0f, 0);//初始化R摩擦轮电机结构体
  MotorInit(&SHOOT.fric_motor[1],FRIC_MOTOR_L_ID, FRIC_MOTOR_L_CAN, FRIC_MOTOR_TYPE, 1, 1.0f, 0);//初始化L摩擦轮电机结构体

  const fp32 pid_fric[3] = {FRIC_SPEED_PID_KP, FIRC_SPEED_PID_KI, FRIC_SPEED_PID_KD};//摩擦轮速度环

  PID_init(&SHOOT.fric_pid[0], PID_POSITION, pid_fric, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);
  PID_init(&SHOOT.fric_pid[1], PID_POSITION, pid_fric, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);//摩擦轮初始化pid

  //拨弹盘相关
  MotorInit(&SHOOT.trigger_motor,TRIGGER_MOTOR_ID, TRIGGER_MOTOR_CAN, TRIGGER_MOTOR_TYPE, 1, 1.0f, 0);//初始化拨弹盘电机结构体
 if (TRIGGER_MOTOR_TYPE == DJI_M2006)
 {
  const fp32 pid_angel_trigger[3] = {TRIGGER_ANGEL_PID_KP, TRIGGER_ANGEL_PID_KI, TRIGGER_ANGEL_PID_KD};//拨弹盘角度环
  const fp32 pid_speed_trigger[3] = {TRIGGER_SPEED_PID_KP, TRIGGER_SPEED_PID_KI, TRIGGER_SPEED_PID_KD};//拨弹盘速度环

  PID_init(&SHOOT.trigger_angel_pid, PID_POSITION, pid_angel_trigger, TRIGGER_ANGEL_PID_MAX_OUT, TRIGGER_ANGEL_PID_MAX_IOUT);
  PID_init(&SHOOT.trigger_speed_pid, PID_POSITION, pid_speed_trigger, TRIGGER_SPEED_PID_MAX_OUT, TRIGGER_SPEED_PID_MAX_IOUT);  //拨弹盘初始化pid
 }

}


/* Shooting state is owned by shoot_task; CAN output is published to gimbal_task. */
ShootControlState shoot_control;
static ControlCommand shoot_command;
static uint8_t gimbal_ready;
static uint32_t shoot_last_ms;
static float shoot_dt;
static int feeder_last_ecd;
static uint8_t feeder_seen;
static uint32_t feeder_sample_ms;

static float approach(float a,float b,float step) {
    return a+ControlClamp(b-a,-step,step);
}
static void cancel_feed(void) {
    shoot_control.busy=0;shoot_control.pending_single=0;
    shoot_control.fire_armed=0;
    SHOOT.REF.trigger_speed_ref=0;
    PID_clear(&SHOOT.trigger_speed_pid);
}
void ShootObserver(void)
{
    uint32_t now=HAL_GetTick();
    uint32_t elapsed=now-shoot_last_ms;
    shoot_dt=ControlClamp(elapsed*0.001f,0,0.01f);shoot_last_ms=now;
    GetMotorMeasure(&SHOOT.trigger_motor);
    GetMotorMeasure(&SHOOT.fric_motor[0]);GetMotorMeasure(&SHOOT.fric_motor[1]);
    SHOOT.FDB.fric_speed_fdb_R=SHOOT.fric_motor[0].fdb.vel;
    SHOOT.FDB.fric_speed_fdb_L=SHOOT.fric_motor[1].fdb.vel;
    SHOOT.FDB.trigger_speed_fdb=SHOOT.trigger_motor.fdb.vel;
    if(SHOOT.trigger_motor.offline || (elapsed>5U && shoot_control.busy)) {
        feeder_seen=0;cancel_feed();
    } else {
        const DjiMotorMeasure_t *m=GetDjiMotorMeasurePoint(1,TRIGGER_MOTOR_ID-1);
        if(!feeder_seen) {
            feeder_last_ecd=SHOOT.trigger_motor.fdb.ecd;feeder_seen=1;
            shoot_control.position=0;shoot_control.target=0;
            feeder_sample_ms=m->last_fdb_time;
        } else if(m->last_fdb_time!=feeder_sample_ms) {
            int delta=(int)SHOOT.trigger_motor.fdb.ecd-feeder_last_ecd;
            if(delta>4096)delta-=8192;else if(delta<-4096)delta+=8192;
            if((uint32_t)(m->last_fdb_time-feeder_sample_ms)>5U && shoot_control.busy)cancel_feed();
            shoot_control.position+=(float)delta*0.000766990394f;
            feeder_last_ecd=SHOOT.trigger_motor.fdb.ecd;feeder_sample_ms=m->last_fdb_time;
        }
        /* Keep the coordinate local to the current shot, avoiding float drift. */
        if(!shoot_control.busy)shoot_control.position=shoot_control.target=0;
    }
}
void ShootSetMode(void)
{
    uint8_t previous=shoot_control.running;
    ControlShootRead(&shoot_command,&gimbal_ready);
    shoot_control.running=shoot_command.enabled && gimbal_ready;
    if(!shoot_control.running || (shoot_control.epoch!=shoot_command.epoch)) {
        cancel_feed();shoot_control.ready_ms=0;shoot_control.friction_ready=0;
        shoot_control.old_fire=shoot_command.fire;
        shoot_control.epoch=shoot_command.epoch;
        if(!shoot_command.enabled)shoot_control.jammed=0;
    }
    if(!previous && shoot_control.running)shoot_control.fire_armed=0;
    /* Holding a fire switch during enable/homing/source change never fires. */
    if(shoot_control.running && shoot_command.fire==CONTROL_FIRE_OFF) {
        shoot_control.fire_armed=1;shoot_control.pending_single=0;
    }
    if(!shoot_control.running) {
        SHOOT.REF.fric_speed_ref_R=SHOOT.REF.fric_speed_ref_L=0;
        PID_clear(&SHOOT.fric_pid[0]);PID_clear(&SHOOT.fric_pid[1]);
    } else {
        SHOOT.REF.fric_speed_ref_R=approach(SHOOT.REF.fric_speed_ref_R,FRIC_R_SPEED,CONTROL_FRIC_RAMP*shoot_dt);
        SHOOT.REF.fric_speed_ref_L=approach(SHOOT.REF.fric_speed_ref_L,FRIC_L_SPEED,CONTROL_FRIC_RAMP*shoot_dt);
    }
}
void ShootReference(void)
{
    uint32_t now=HAL_GetTick();
    float heat=0,limit=0,cooling=0;uint8_t power=0;
    uint8_t heat_ok=(uint8_t)ControlHeatRead(&heat,&limit,&cooling,&power);
    shoot_control.heat_valid=heat_ok && power;
    if(heat_ok) {
        shoot_control.estimated_heat=fmaxf(heat,shoot_control.estimated_heat-cooling*shoot_dt);
        SHOOT.heat=(uint16_t)shoot_control.estimated_heat;SHOOT.heat_limit=(uint16_t)limit;
    }
    uint8_t motors_ok=!SHOOT.trigger_motor.offline && !SHOOT.fric_motor[0].offline && !SHOOT.fric_motor[1].offline;
    uint8_t at_speed=shoot_control.running && motors_ok &&
        fabsf(SHOOT.FDB.fric_speed_fdb_R-FRIC_R_SPEED)<CONTROL_FRIC_TOLERANCE &&
        fabsf(SHOOT.FDB.fric_speed_fdb_L-FRIC_L_SPEED)<CONTROL_FRIC_TOLERANCE &&
        fabsf(SHOOT.REF.fric_speed_ref_R-FRIC_R_SPEED)<1 && fabsf(SHOOT.REF.fric_speed_ref_L-FRIC_L_SPEED)<1;
    if(at_speed) {
        if(shoot_control.ready_ms<CONTROL_FRIC_READY_MS)shoot_control.ready_ms+=(uint32_t)(shoot_dt*1000+0.5f);
    } else shoot_control.ready_ms=0;
    shoot_control.friction_ready=shoot_control.ready_ms>=CONTROL_FRIC_READY_MS;
    SHOOT.state=shoot_control.friction_ready?FRIC_READY:FRIC_NOT_READY;
    if(shoot_command.fire==CONTROL_FIRE_SINGLE && shoot_control.old_fire==CONTROL_FIRE_OFF &&
       shoot_control.fire_armed && shoot_control.running) {
        shoot_control.pending_single=1;shoot_control.request_ms=now;
    }
    shoot_control.old_fire=shoot_command.fire;
    if(!shoot_control.running || !motors_ok || shoot_control.jammed ||
       (shoot_control.busy && (!at_speed || !shoot_control.heat_valid))) {
        cancel_feed();SHOOT.mode=LOAD_STOP;return;
    }
    if(shoot_command.fire==CONTROL_FIRE_OFF) {
        /* Middle means no feeding immediately, including an interrupted index. */
        shoot_control.busy=0;SHOOT.REF.trigger_speed_ref=0;
        PID_clear(&SHOOT.trigger_speed_pid);SHOOT.mode=LOAD_STOP;return;
    }
    if(shoot_control.pending_single && (uint32_t)(now-shoot_control.request_ms)>2000U)shoot_control.pending_single=0;
    if(shoot_control.busy) {
        float error=shoot_control.target-shoot_control.position;
        if((uint32_t)(now-shoot_control.shot_ms)>CONTROL_SHOT_TIMEOUT_MS) {
            shoot_control.jammed=1;cancel_feed();SHOOT.mode=LOAD_BLOCK;return;
        }
        if(fabsf(error)<0.12f && fabsf(SHOOT.FDB.trigger_speed_fdb)<5.0f) {
            shoot_control.busy=0;shoot_control.completed++;shoot_control.last_shot_ms=now;
            SHOOT.REF.trigger_speed_ref=0;PID_clear(&SHOOT.trigger_speed_pid);
        } else SHOOT.REF.trigger_speed_ref=ControlClamp(30.0f*error,-CONTROL_FEEDER_RATE,CONTROL_FEEDER_RATE);
    } else {
        SHOOT.REF.trigger_speed_ref=0;
        uint8_t request=shoot_control.pending_single ||
            (shoot_command.fire==CONTROL_FIRE_BURST && shoot_control.fire_armed);
        if(request && shoot_control.friction_ready && shoot_control.heat_valid &&
           shoot_control.estimated_heat+CONTROL_HEAT_PER_SHOT+CONTROL_HEAT_MARGIN<=limit &&
           (uint32_t)(now-shoot_control.last_shot_ms)>=CONTROL_SHOT_INTERVAL_MS) {
#if CONTROL_FEEDER_POCKETS > 0
            shoot_control.target=shoot_control.position+CONTROL_FEEDER_DIRECTION*
                6.283185307f*CONTROL_FEEDER_GEAR/(float)CONTROL_FEEDER_POCKETS;
            shoot_control.busy=1;shoot_control.shot_ms=now;shoot_control.pending_single=0;
            shoot_control.estimated_heat+=CONTROL_HEAT_PER_SHOT;
#endif
        }
    }
    SHOOT.mode=shoot_control.busy?(shoot_command.fire==CONTROL_FIRE_BURST?LOAD_BURSTFIRE:LAOD_BULLET):LOAD_STOP;
}
void ShootConsole(void)
{
    if(!shoot_control.running || SHOOT.fric_motor[0].offline || SHOOT.fric_motor[1].offline) {
        SHOOT.fric_motor[0].set.curr=SHOOT.fric_motor[1].set.curr=0;
        PID_clear(&SHOOT.fric_pid[0]);PID_clear(&SHOOT.fric_pid[1]);
    } else {
        SHOOT.fric_motor[0].set.curr=PID_calc(&SHOOT.fric_pid[0],SHOOT.FDB.fric_speed_fdb_R,SHOOT.REF.fric_speed_ref_R);
        SHOOT.fric_motor[1].set.curr=PID_calc(&SHOOT.fric_pid[1],SHOOT.FDB.fric_speed_fdb_L,SHOOT.REF.fric_speed_ref_L);
    }
    if(!shoot_control.running || !shoot_control.busy || SHOOT.trigger_motor.offline) {
        SHOOT.trigger_motor.set.curr=0;PID_clear(&SHOOT.trigger_speed_pid);
    } else SHOOT.trigger_motor.set.curr=PID_calc(&SHOOT.trigger_speed_pid,SHOOT.FDB.trigger_speed_fdb,SHOOT.REF.trigger_speed_ref);
}
void ShootSendCmd(void)
{
    ControlShooterOutput out={0};
    out.right_current=SHOOT.fric_motor[0].set.curr;out.left_current=SHOOT.fric_motor[1].set.curr;
    out.feeder_current=SHOOT.trigger_motor.set.curr;
    out.right_speed=SHOOT.FDB.fric_speed_fdb_R;out.left_speed=SHOOT.FDB.fric_speed_fdb_L;
    out.friction=shoot_control.running;out.updated_ms=HAL_GetTick();ControlShootPublish(&out);
}
