#include "debug_task.h"
#include "rm3508_drv.h"
#include "can_bsp.h"
#include "fdcan.h"
#include "dm4310_drv.h"
#include "chassisL_task.h"
#include "chassisR_task.h"

float vofa_buf[vofa_ch];
float vofa_occupy_flag = 9000;



float G3508_torque_target = 0.5f;
float DM4310_torque_target = 0.5f;

// void vofa_set_ch(uint8_t ch, float *value)
// {
//     vofa_buf[ch] = *value;
// }//未验证

extern vmc_leg_t left;
extern vmc_leg_t right;
extern chassis_t chassis_move;

void Debug_task(void)
{
    osDelay(4000);

    *((uint32_t *)&vofa_buf[vofa_ch-1]) = 0x7F800000U;
    // vofa_buf[vofa_ch - 2] = vofa_occupy_flag;




    while(1)
    {
        HAL_UART_Transmit_IT(&huart1, (uint8_t*)vofa_buf, sizeof(vofa_buf));
        osDelay(5);
    }
}