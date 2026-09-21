#ifndef __SUPERCAP_TASK_H
#define __SUPERCAP_TASK_H

#include "main.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "can_bsp.h"
#include "fdcan.h"


typedef enum
{
  DISCHARGE = 0,
  CHARGE = 1,
  WAIT = 2,
  SOFRSTART_PROTECTION = 3,
  OVER_LOAD_PROTECTTION = 4,
  OVP_BAT_PROTECTION = 5,
  UVP_BAT_PROTECTION = 6,
  UVP_CAP_PROTECTION = 7,
  OTP_PROTECTION = 8,
  BOOM_PROTECTION = 9,
  CAN_OFFLINE = 10,
} SuperCapStateTypeDef;


typedef enum
{
  UNREADY = 0,
  READY = 1,
} SuperCapReadyTypeDef;


//电容给电控的数据使用ALL_state来查看
typedef struct {
  uint8_t ready;//在线状态
  uint8_t state; //状态
  uint8_t energy;//电容剩余电量
  uint8_t power;//电容输出功率
  uint8_t BatVoltage; //通过超级电容监控电池电压
  uint8_t BatPower;
}SuperCapDataTypeDef;

//extern SuperCapDataTypeDef ALL_state;
void SuperCapData_RxCallback(uint32_t ID, uint8_t* Data);
void SuperCap_SetState(uint8_t state);
void SuperCap_SetPower(uint8_t power);
void SuperCap_task(void);


#endif /* INC_SUPERCAP_H */