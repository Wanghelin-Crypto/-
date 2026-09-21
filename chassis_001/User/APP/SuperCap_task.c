#include "SuperCap_task.h"
#include "string.h"
#include "Referee.h"



static uint8_t Supercap_TX_DATA[4];
SuperCapDataTypeDef SuperCap_Data;
extern Referee_t Referee;

void SuperCapData_RxCallback(uint32_t ID, uint8_t* Data)
{
    if(ID==0x150UL)
        {
            memcpy(&SuperCap_Data,Data,sizeof(SuperCap_Data));
        }
}
/*设置超级电容状态，0为关闭，1为开启*/
void SuperCap_SetState(uint8_t state)
{
    Supercap_TX_DATA[0]=state;
}
/*设置超级电容充电功率（裁判系统限制功率）*/
void SuperCap_SetPower(uint8_t power)
{
    Supercap_TX_DATA[2] = power;
}

void SuperCap_task(void)
{
    SuperCap_SetState(1); //开关超级电容
    while (1)    
    {
        SuperCap_SetPower(Referee.RobotStatus.Chassis_Power_Limit-3); //设置超级电容充电功率
        // SuperCap_SetPower(30); //设置超级电容充电功率
        canx_send_data(&hfdcan3, 0x050UL, (uint8_t *)&Supercap_TX_DATA, sizeof(Supercap_TX_DATA)); //通过can3向超级电容发送控制指令
        osDelay(5);
    }

}

