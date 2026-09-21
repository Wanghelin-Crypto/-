/**
 * @file Referee.c
 * @brief RoboMaster 裁判系统通信 v1.6.1 - 纯C语言版
 */
#include "Referee.h"
#include <math.h>
#include <string.h>
#include "usart.h"
#include "FreeRTOS.h"
#include "can_bsp.h"
#include "fdcan.h"
#include "freertos.h"
#include "cmsis_os.h"



/* 全局变量 */
Referee_t Referee = {0};

/* 函数声明 */
static void Referee_DataParser(Ref_t *frame);
static void Referee_CheckOnline(void);
static void Referee_CheckRobotStatus(void);

/**
 * @brief Referee 初始化
 */
void Referee_Init(void) {
    /* 清零全局结构体 */
    memset(&Referee, 0, sizeof(Referee_t));
}

/**
 * @brief 检查在线状态
 */
static void Referee_CheckOnline(void) {
    Referee.isOnline = 0;
}

/**
 * @brief 检查机器人状态
 */
static void Referee_CheckRobotStatus(void) {
    Referee.Updated_RobotStatus = 0;
    
    if (!Referee.RobotStatus.Robot_ID && Referee.RobotID_Last) {
        Referee.RobotStatus.Robot_ID = Referee.RobotID_Last;
    }
}

void send_booster_Barrel_Heat(void)
{
    uint8_t tx_data[8];
    uint16_t heat_limit = Referee.RobotStatus.Shooter_Barrel_Heat_Limit;
    uint16_t barrel_heat = Referee.PowerHeat.shooter_17mm_barrel_heat;
    uint16_t shooder_cooling = Referee.RobotStatus.Shooter_Barrel_Cooling_Value;
    uint16_t shooder_speed = (uint16_t)(Referee.Shooting.Bullet_Speed*100);
    tx_data[0] = (heat_limit >> 8) & 0xFF;     // 高8位
    tx_data[1] = heat_limit & 0xFF;            // 低8位
    tx_data[2] = (barrel_heat >> 8) & 0xFF;    // 高8位
    tx_data[3] = barrel_heat & 0xFF;           // 低8位
    tx_data[4] = (shooder_cooling >> 8) & 0xFF;    // 高8位
    tx_data[5] = shooder_cooling & 0xFF;           // 低8位
    tx_data[6] = (shooder_speed >> 8) & 0xFF;    // 高8位
    tx_data[7] = shooder_speed & 0xFF;           // 低8位
    canx_send_data(&hfdcan3, 0x500, tx_data, 8);
}

/**
 * @brief Referee任务
 */
void Referee_task(void) {
    
    static uint32_t online_check_counter = 0;
    static uint32_t status_check_counter = 0;
    Referee_Init();
    while (1) {
        /* 每10ms运行一次任务 */
        
        /* 计数器递增 */
        online_check_counter++;
        status_check_counter++;
        
        /* 每500ms检查一次在线状态（10ms * 50 = 500ms） */
        if (online_check_counter >= 50) {
            Referee_CheckOnline();
            online_check_counter = 0;  /* 复位计数器 */
        }
        
        /* 每1000ms检查一次机器人状态（10ms * 100 = 1000ms） */
        if (status_check_counter >= 100) {
            Referee_CheckRobotStatus();
            status_check_counter = 0;  /* 复位计数器 */
        }
        send_booster_Barrel_Heat();
        /* 延时10ms */
        osDelay(10);
    }
}

/**
 * @brief 数据处理
 */
static void Referee_DataParser(Ref_t *frame) {
    switch (frame->CMD_ID) {
        case Ref_CMDID_GameStatus:
            if (frame->Header.DataLen == sizeof(Ref_GameStatus_t)) {
                memcpy(&Referee.GameStatus, frame->Data, sizeof(Ref_GameStatus_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_HP:
            if (frame->Header.DataLen == sizeof(Ref_HP_t)) {
                memcpy(&Referee.HP, frame->Data, sizeof(Ref_HP_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_Event:
            if (frame->Header.DataLen == sizeof(Ref_Event_t)) {
                memcpy(&Referee.Event, frame->Data, sizeof(Ref_Event_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_SupplyAction:
            if (frame->Header.DataLen == sizeof(Ref_SupplyAction_t)) {
                memcpy(&Referee.SupplyAction, frame->Data, sizeof(Ref_SupplyAction_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_RobotStatus:
            if (frame->Header.DataLen == sizeof(Ref_RobotStatus_t)) {
                memcpy(&Referee.RobotStatus, frame->Data, sizeof(Ref_RobotStatus_t));
                
                if (Referee.RobotStatus.Robot_ID) {
                    Referee.RobotID_Last = Referee.RobotStatus.Robot_ID;
                }
                
                if (Referee.RobotStatus.Chassis_Power_Limit) {
                    Referee.Chassis_Power_Limit_Last = Referee.RobotStatus.Chassis_Power_Limit;
                }
                
                /* 调用CAN回调函数 */
                /* RefByCAN_RobotStatus_TxCbHandler(); */
                Referee.Updated_RobotStatus = 1;
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_PowerHeat:
            if (frame->Header.DataLen == sizeof(Ref_PowerHeat_t)) {
                memcpy(&Referee.PowerHeat, frame->Data, sizeof(Ref_PowerHeat_t));
                /* RefByCAN_ChassisPower_TxCbHandler(); */
                /* RefByCAN_Heat_TxCbHandler(); */
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_RobotPos:
            if (frame->Header.DataLen == sizeof(Ref_RobotPos_t)) {
                memcpy(&Referee.Pos, frame->Data, sizeof(Ref_RobotPos_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_Buff:
            if (frame->Header.DataLen == sizeof(Ref_Buff_t)) {
                memcpy(&Referee.Buff, frame->Data, sizeof(Ref_Buff_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_AirSupport:
            if (frame->Header.DataLen == sizeof(Ref_AirSupport_t)) {
                memcpy(&Referee.AirSupport, frame->Data, sizeof(Ref_AirSupport_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_GotDamage:
            if (frame->Header.DataLen == sizeof(Ref_GotDamage_t)) {
                memcpy(&Referee.GotDamage, frame->Data, sizeof(Ref_GotDamage_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_Shooting:
            if (frame->Header.DataLen == sizeof(Ref_Shooting_t)) {
                memcpy(&Referee.Shooting, frame->Data, sizeof(Ref_Shooting_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_Allowance:
            if (frame->Header.DataLen == sizeof(Ref_Allowance_t)) {
                memcpy(&Referee.Allowance, frame->Data, sizeof(Ref_Allowance_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_RfidState:
            if (frame->Header.DataLen == sizeof(Ref_RfidStatus_t)) {
                memcpy(&Referee.RfidStatus, frame->Data, sizeof(Ref_RfidStatus_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_DartClientCmd:
            if (frame->Header.DataLen == sizeof(Ref_DartClientCmd_t)) {
                memcpy(&Referee.DartClientCmd, frame->Data, sizeof(Ref_DartClientCmd_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_GroundRobotPos:
            if (frame->Header.DataLen == sizeof(Ref_GroundRobotPos_t)) {
                memcpy(&Referee.GroundRobotPos, frame->Data, sizeof(Ref_GroundRobotPos_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_RadarMarking:
            if (frame->Header.DataLen == sizeof(Ref_RadarMarking_t)) {
                memcpy(&Referee.RadarMarking, frame->Data, sizeof(Ref_RadarMarking_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_SentryInfo:
            if (frame->Header.DataLen == sizeof(Ref_SentryInfo_t)) {
                memcpy(&Referee.SentryInfo, frame->Data, sizeof(Ref_SentryInfo_t));
                Referee.isOnline = 1;
            }
            break;
            
        case Ref_CMDID_RadarInfo:
            if (frame->Header.DataLen == sizeof(Ref_RadarInfo_t)) {
                memcpy(&Referee.RadarInfo, frame->Data, sizeof(Ref_RadarInfo_t));
                Referee.isOnline = 1;
            }
            break;
            
        default:
            break;
    }
}

/**
 * @brief UART回调函数
 */
void Referee_UART_RxCbHandler(uint8_t *Data, uint32_t Len) {
    Ref_Header_t *header;
    uint32_t FrameLen = 0;
    
    while (Len >= sizeof(Ref_Header_t) + 2) {
        header = (Ref_Header_t *)Data;
        
        if (header->SOF != Ref_SOF) {
            return;
        }
        
        if (!Ref_CheckCRC_Header(header)) {
            return;
        }
        
        FrameLen = sizeof(Ref_Header_t) + sizeof(uint16_t) + header->DataLen + 2;
        
        if (header->DataLen > 512 || FrameLen > Len) {
            return;
        }
        
        if (!Ref_CheckCRC_Frame((Ref_t *)Data)) {
            Data += FrameLen;
            Len -= FrameLen;
            continue;
        }
        
        Referee_DataParser((Ref_t *)Data);
        
        if (Len >= FrameLen) {
            Len -= FrameLen;
            Data += FrameLen;
        } else {
            return;
        }
    }
}


/**
 * @brief 发送数据
 */
void Referee_Send(Ref_Header_t *header, uint16_t *CRC16) {
     extern osMutexId uart10_mutexHandle;    //uart10互斥锁句柄
    
    if(osMutexWait(uart10_mutexHandle, 10) == osOK) {
        Ref_CalcCRC_Header(header);
        Ref_CalcCRC_Frame(&header->SOF, header->DataLen, CRC16);
        HAL_UART_Transmit_IT(&huart10,(uint8_t *)header,sizeof(Ref_Header_t) + 2 + header->DataLen + 2);
        osMutexRelease(uart10_mutexHandle);
    }
}

/**
 * @brief 设置交换头
 */
void Referee_SetExchHeader(Ref_ExchData_Header_t *header) {
    uint8_t ID = Referee.RobotStatus.Robot_ID;
    
    if (!ID) {
        ID = Ref_RobotID_B_Infantry1;
    }
    
    header->Sender_ID = ID;
    header->Receiver_ID = Ref_GetClientFromRobot(ID);
}

/**
 * @brief 获取Referee指针
 */
Referee_t *Referee_Point(void) {
    return &Referee;
}