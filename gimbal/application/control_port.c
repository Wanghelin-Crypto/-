#include "control_port.h"
#include "CAN_receive.h"
#include "gimbal_can_debug.h"
#include "gimbal_behaviour.h"
#include "usart.h"
#include <string.h>
const uint32_t control_firmware_id=0x26092008U;
ControlSelector control_selector;
ControlReferee control_referee;
ControlTxQueue control_tx;
ControlChassisHeat control_chassis_heat;
volatile ControlDiagnostics control_diagnostics;
volatile uint32_t control_uart_errors;
volatile uint8_t control_gimbal_ready;
volatile uint32_t control_imu_gyro_ms, control_imu_accel_ms;
volatile uint8_t control_imu_seen;
static ControlShooterOutput shooter;
static volatile uint16_t rx_head,rx_tail;
static volatile uint8_t rx_ring[1024],rx_error;
static uint32_t last_current,last_mode,last_motion,last_telemetry;
static uint8_t last_running_mode, last_ready;
extern Gimbal_s gimbal_direct;
void ControlPortInit(void) {
    /* USART1's existing 115200 8N1 RX pin is PB7. Keep USART3/6 intact. */
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_ENABLE_IT(&huart1,UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(&huart1,UART_IT_ERR);
}
void USART1_IRQHandler(void) {
    uint32_t status=USART1->SR;
    if(status & (USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)) {
        uint8_t byte=(uint8_t)USART1->DR;
        if(status & (USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)) {rx_error=1;control_uart_errors++;}
        else {
            uint16_t next=(rx_head+1U)&1023U;
            if(next==rx_tail){rx_error=1;control_uart_errors++;}
            else {rx_ring[rx_head]=byte;rx_head=next;}
        }
    }
    if((USART1->SR & USART_SR_TC) && (USART1->CR1 & USART_CR1_TCIE))HAL_UART_IRQHandler(&huart1);
}
int RcSnapshot(RC_ctrl_t *out) {
    uint32_t irq=__get_PRIMASK();int online;
    __disable_irq();*out=*get_remote_control_point();online=!GetRcOffline();__set_PRIMASK(irq);
    for(unsigned i=0;i<4;i++)if(out->rc.ch[i]<-700 || out->rc.ch[i]>700)online=0;
    if(out->rc.s[0]<1 || out->rc.s[0]>3 || out->rc.s[1]<1 || out->rc.s[1]>3)online=0;
    return online;
}
void ControlPortPoll(void) {
    ControlInput rc={0},keyboard;RC_ctrl_t raw;
    uint32_t now=HAL_GetTick(),irq=__get_PRIMASK();
    __disable_irq();
    if(rx_error){rx_tail=rx_head;rx_error=0;control_referee.used=0;control_referee.input.online=0;
                 control_referee.status_seen=control_referee.heat_seen=0;}
    __set_PRIMASK(irq);
    for(unsigned i=0;i<256 && rx_tail!=rx_head;i++) {
        uint8_t b=rx_ring[rx_tail];rx_tail=(rx_tail+1U)&1023U;ControlRefereeFeed(&control_referee,b,now);
    }
    rc.online=(uint8_t)RcSnapshot(&raw);
    if(rc.online){
        for(unsigned i=0;i<4;i++)rc.ch[i]=raw.rc.ch[i];
        rc.sw[0]=raw.rc.s[0];rc.sw[1]=raw.rc.s[1];rc.keys=raw.key.v;
        rc.mouse_x=raw.mouse.x;rc.mouse_y=raw.mouse.y;rc.left=raw.mouse.press_l;rc.right=raw.mouse.press_r;
    }
#if CONTROL_KEYBOARD_UART1
    keyboard=control_referee.input;
    keyboard.online=keyboard.online && (uint32_t)(now-control_referee.control_ms)<CONTROL_INPUT_TIMEOUT_MS;
#else
    keyboard=rc;
#endif
    ControlSelect(&control_selector,&rc,&keyboard,now);
    for(unsigned i=0;i<4;i++)control_diagnostics.ch[i]=raw.rc.ch[i];
    control_diagnostics.rc_online=rc.online;
    control_diagnostics.left_switch=raw.rc.s[CONTROL_LEFT_SWITCH];
    control_diagnostics.right_switch=raw.rc.s[CONTROL_RIGHT_SWITCH];
    control_diagnostics.source=control_selector.source;
    control_diagnostics.enabled=control_selector.command.enabled;
    control_diagnostics.stopped_seen=control_selector.stopped_seen;
    if((rc.online && rc.sw[CONTROL_LEFT_SWITCH]==RC_SW_DOWN) ||
       (control_selector.source==CONTROL_REFEREE && keyboard.online && (keyboard.keys & KEY_PRESSED_OFFSET_F)))
        control_diagnostics.latched_fault=CONTROL_BLOCK_RUN;
    if(control_selector.command.enabled)control_diagnostics.block_reason=CONTROL_BLOCK_RUN;
    else if(control_selector.source==CONTROL_DR16) {
        control_diagnostics.block_reason=!rc.online?CONTROL_BLOCK_RC_OFFLINE:
            raw.rc.s[CONTROL_LEFT_SWITCH]==RC_SW_DOWN?CONTROL_BLOCK_STOP:CONTROL_BLOCK_WAIT_STOP;
    } else control_diagnostics.block_reason=!keyboard.online?CONTROL_BLOCK_RC_OFFLINE:CONTROL_BLOCK_KEYBOARD_IDLE;
}
int ControlImuFresh(void) {
    /* Snapshot timestamps before reading the clock. The realtime IMU task
     * must not replace them with a newer tick after 'now' has been captured. */
    uint32_t irq=__get_PRIMASK();__disable_irq();
    uint32_t gyro=control_imu_gyro_ms,accel=control_imu_accel_ms;
    uint8_t seen=control_imu_seen;
    uint32_t now=HAL_GetTick();
    __set_PRIMASK(irq);
    control_diagnostics.gyro_age_ms=seen&1?(uint32_t)(now-gyro):0xffffffffU;
    control_diagnostics.accel_age_ms=seen&2?(uint32_t)(now-accel):0xffffffffU;
    return seen==3 && (uint32_t)(now-gyro)<CONTROL_IMU_TIMEOUT_MS &&
           (uint32_t)(now-accel)<CONTROL_IMU_TIMEOUT_MS;
}
void ControlCanReceive(CAN_HandleTypeDef *can,const CAN_RxHeaderTypeDef *h,const uint8_t *d) {
    if(can!=&hcan1 || h->IDE!=CAN_ID_STD || h->RTR!=CAN_RTR_DATA || h->DLC!=8 || h->StdId!=0x500)return;
    control_chassis_heat.limit=(uint16_t)((d[0]<<8)|d[1]);
    control_chassis_heat.heat=(uint16_t)((d[2]<<8)|d[3]);
    control_chassis_heat.cooling=(uint16_t)((d[4]<<8)|d[5]);
    control_chassis_heat.speed_cms=(uint16_t)((d[6]<<8)|d[7]);
    control_chassis_heat.received_ms=HAL_GetTick();control_chassis_heat.count++;
}
void ControlShootRead(ControlCommand *c,uint8_t *ready) {
    uint32_t irq=__get_PRIMASK();__disable_irq();
    *c=control_selector.command;*ready=control_gimbal_ready;__set_PRIMASK(irq);
}
void ControlShootPublish(const ControlShooterOutput *out) {
    uint32_t irq=__get_PRIMASK();__disable_irq();shooter=*out;__set_PRIMASK(irq);
}
int ControlHeatRead(float *heat,float *limit,float *cooling,uint8_t *power) {
    uint32_t now=HAL_GetTick();
    /* This runs in the lower-priority shoot task: copy state atomically. */
    uint32_t irq=__get_PRIMASK();__disable_irq();
    uint8_t direct=control_referee.status_seen && control_referee.heat_seen &&
        (uint32_t)(now-control_referee.status_ms)<CONTROL_HEAT_TIMEOUT_MS &&
        (uint32_t)(now-control_referee.heat_ms)<CONTROL_HEAT_TIMEOUT_MS;
    if(direct){*heat=control_referee.heat;*limit=control_referee.heat_limit;
        *cooling=control_referee.cooling;*power=control_referee.shooter_power;}
#if CONTROL_HEAT_POLICY == CONTROL_HEAT_H7_PROXY
    else if(!control_referee.status_seen && control_chassis_heat.count &&
            (uint32_t)(now-control_chassis_heat.received_ms)<CONTROL_HEAT_TIMEOUT_MS){
        *heat=control_chassis_heat.heat;*limit=control_chassis_heat.limit;
        *cooling=control_chassis_heat.cooling;*power=1;direct=1;
    }
#elif CONTROL_HEAT_POLICY == CONTROL_HEAT_BENCH
    else {*heat=0;*limit=1000;*cooling=100;*power=1;direct=1;}
#endif
    __set_PRIMASK(irq);
    return direct && *limit>0;
}
static void service(uint8_t bus) {
    int n=ControlTxNext(&control_tx,bus);if(n<0)return;
    CAN_TxHeaderTypeDef h={0};uint32_t mailbox,irq=__get_PRIMASK();
    CAN_HandleTypeDef *can=bus==1?&hcan1:&hcan2;
    h.StdId=control_tx_ids[n];h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=8;
    __disable_irq();
    HAL_StatusTypeDef status=HAL_BUSY;
    if(HAL_CAN_GetTxMailboxesFreeLevel(can))status=CanSubmit(can,&h,control_tx.slot[n].data,&mailbox);
    GimbalDebugTx(can,h.StdId,status,control_tx.slot[n].data);
    __set_PRIMASK(irq);
    ControlTxDone(&control_tx,(unsigned)n,status==HAL_OK);
}
void ControlPortSend(void) {
    uint32_t now=HAL_GetTick();uint8_t out[3][8],curr[8];
    ControlCommand *c=&control_selector.command;
    uint8_t ready=c->enabled && control_gimbal_ready;
    uint8_t mode=ready?c->chassis_mode:0;
    uint8_t shoot_ok=ready && (uint32_t)(now-shooter.updated_ms)<10U;
    ControlPackChassis(out,mode,ready,shoot_ok && shooter.friction,c->x,c->y,
        CONTROL_YAW_RELATIVE_SIGN*(gimbal_direct.yaw.fdb.pos-CONTROL_YAW_ZERO_RAD),
        shooter.left_speed,shooter.right_speed,gimbal_pitch_rc.angle_rad);
    /* 0x401 carries one coherent X/Y/height snapshot. Right switch UP selects
     * height; its stick gate has already zeroed X/Y in ControlSelect. */
    if(ready && c->source==CONTROL_DR16 && c->height_mode &&
       c->height>=-660 && c->height<=660) {
        uint16_t height_raw=(uint16_t)c->height;
        out[1][4]=(uint8_t)height_raw;
        out[1][5]=(uint8_t)(height_raw>>8);
    }
    /* During an enable transition, publish fresh zero speed first. Translation
     * is released on the next 5 ms update; no previous movement is resurrected. */
    if(mode!=last_running_mode) {
        memset(out[1],0,6);ControlTxOffer(&control_tx,3,out[1],now);
        ControlTxOffer(&control_tx,2,out[0],now);
        last_motion=last_mode=now;last_running_mode=mode;
    }
    if((uint32_t)(now-last_mode)>=10U){ControlTxOffer(&control_tx,2,out[0],now);last_mode=now;}
    if((uint32_t)(now-last_motion)>=5U){ControlTxOffer(&control_tx,3,out[1],now);last_motion=now;}
    if((uint32_t)(now-last_telemetry)>=20U){ControlTxOffer(&control_tx,4,out[2],now);last_telemetry=now;}
    if((uint32_t)(now-last_current)>=2U || ready!=last_ready) {
        ControlPackCurrents(curr,0,0,shoot_ok?shooter.feeder_current:0,1);ControlTxOffer(&control_tx,0,curr,now);
        ControlPackCurrents(curr,shoot_ok?shooter.right_current:0,shoot_ok?shooter.left_current:0,0,2);
        ControlTxOffer(&control_tx,1,curr,now);last_current=now;last_ready=ready;
    }
    service(1);service(2);
}
