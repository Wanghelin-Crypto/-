#ifndef _CAN_BSP_H
#define _CAN_BSP_H


#include "main.h"

typedef FDCAN_HandleTypeDef hcan_t;

extern void FDCAN1_Config(void);
extern void FDCAN2_Config(void);
extern uint8_t canx_send_data(FDCAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len);

/* CAN3看门狗相关声明 */
extern volatile uint32_t can3_last_rx_time;  // CAN3最后接收时间戳
extern volatile uint8_t can3_watchdog_flag;  // CAN3看门狗标志位
extern void CAN3_Watchdog_Init(void);        // 看门狗初始化
extern void CAN3_Watchdog_Feed(void);        // 喂狗函数
extern uint8_t CAN3_Watchdog_Check(void);    // 检查看门狗状态
extern uint8_t CAN3_Watchdog_Get_state(void);
extern void CAN3_Restart(void);              // CAN3重启函数



#endif
