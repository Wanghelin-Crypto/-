/**
 * @file Client_UI.c
 * @brief RoboMaster 裁判系统通信
 * @attention
 * @hardware H-V1 H-V2
 * @version 0.1
 * @date 2024-03-02
 * @author he
 * @copyright Copyright (c) LNPU TCN
 *
 */
#include "Client_UI.h"
#include "Client_UI_Backend.h"

#include "math.h"
#include "string.h" // memcpy
#include <stdio.h>
#include "Referee.h"
#include "Referee_Protocol.h"
#include "SuperCap_task.h"
#include "dr16_task.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "chassisR_task.h"

#define BIAS_X 960
#define BIAS_Y 480
#define SuCap_Bar_Y 40
#define Left_Text_X 60
#define Left_Status_X 200
#define circle_y_offset 8
#define circle_x_offset 150

extern SuperCapDataTypeDef SuperCap_Data;
extern Host_Ctrl_t host_ctrl;
extern chassis_t chassis_move;
extern Gimbal_t gimbal_ctrl;

static UI_Item Text_Chassis;
static UI_Item Text_Spin;
static UI_Item Text_Gimbal;
static UI_Item Text_Booster;

static UI_Item circle_Chassis;
static UI_Item circle_Spin;
static UI_Item circle_Gimbal;
static UI_Item circle_Booster;



static UI_Item Bar_SucapVoltage;  //超级电容剩余容量条
static UI_Item Bar_SucapVoltage_edging_1;  //超级电容剩余容量条边框
static UI_Item Bar_SucapVoltage_edging_2;
static UI_Item Bar_SucapVoltage_edging_3;
static UI_Item Bar_SucapVoltage_edging_4;
static UI_Item Relative_Angle;
static UI_Item booster_speed;

char booster_speed_str[20];

void UI_task(void)
{
    UI_Item_NewWithString(&Text_Spin, 0, GC_Orange, 2, "Spin", 8, Left_Text_X, 820, 16);
    UI_Item_NewWithString(&Text_Booster, 0, GC_Orange, 2, "Booster", 8, Left_Text_X, 760, 16);

    UI_Item_NewWithParams(&circle_Spin, 0, GC_Yellow, 6);

    UI_Item_NewWithParams(&circle_Booster, 0, GC_Yellow, 6);

    UI_Item_NewWithParams(&Bar_SucapVoltage, 0, GC_Green, 15);

    UI_Item_NewWithParams(&Bar_SucapVoltage_edging_1, 0, GC_RedBule, 4);
    UI_Item_NewWithParams(&Bar_SucapVoltage_edging_2, 0, GC_RedBule, 4);
    UI_Item_NewWithParams(&Bar_SucapVoltage_edging_3, 0, GC_RedBule, 4);
    UI_Item_NewWithParams(&Bar_SucapVoltage_edging_4, 0, GC_RedBule, 4);

    UI_Item_DrawCircle(&circle_Spin, Left_Text_X + circle_x_offset, 820 - circle_y_offset, 16);
    UI_Item_DrawCircle(&circle_Booster, Left_Text_X + circle_x_offset, 760 - circle_y_offset, 16);

    UI_Item_DrawLine(&Bar_SucapVoltage_edging_1,710,50,1210,50);
    UI_Item_DrawLine(&Bar_SucapVoltage_edging_2,710,30,1210,30);
    UI_Item_DrawLine(&Bar_SucapVoltage_edging_3,710,50,710,30);
    UI_Item_DrawLine(&Bar_SucapVoltage_edging_4,1210,50,1210,30);

    UI_Item_NewWithParams(&Relative_Angle, 0, GC_RedBule, 7);
    
    UI_Item_NewWithParams(&booster_speed, 0, GC_RedBule, 2);
    

    while (1) {
        if(chassis_move.spin_flag == 1) {
            UI_Item_SetColor(&circle_Spin, GC_Green);
        }
        else{
            UI_Item_SetColor(&circle_Spin, GC_Yellow);
        }

        if(gimbal_ctrl.booster_state == 1) {
            UI_Item_SetColor(&circle_Booster, GC_Green);
        }
        else{
            UI_Item_SetColor(&circle_Booster, GC_Yellow);
        }



        // 更新超级电容剩余容量
        UI_Item_DrawLine(&Bar_SucapVoltage,710,40,710 + (int)(500.0f * ( SuperCap_Data.energy/ 100.0f)),40);
        
        // 更新底盘相对角度
        float arc_rotation = ((float)host_ctrl.RelativeAngle/1000.0f) * 180.0f / PI + 330.0f;
        while(arc_rotation >= 360.0f) arc_rotation -= 360.0f;
        while(arc_rotation < 0.0f) arc_rotation += 360.0f;
        UI_Item_DrawArc(&Relative_Angle, 960, 540, 300, 60, arc_rotation);

        sprintf(booster_speed_str, "%d", (int)((gimbal_ctrl.Booster_Speed_L - gimbal_ctrl.Booster_Speed_R)*0.5));


        UI_Item_DrawString(&booster_speed,booster_speed_str,sizeof(booster_speed_str),900,400,12);

        osDelay(20);
    }
}

/*********************************END OF FILE*********************************/