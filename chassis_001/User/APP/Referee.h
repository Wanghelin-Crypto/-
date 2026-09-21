/**
 * @file Referee.h
 * @brief RoboMaster 裁判系统通信 v1.6.1
 * @attention
 * @hardware 
 * @version 1.6.1-alpha
 * @date 2024-03-23
 * @author he
 * @copyright Copyright (c) LNPU TCN
 *
 */
#ifndef __REFEREE_H
#define __REFEREE_H

#include "Referee_Protocol.h"

#pragma pack(1)
typedef struct {
    Ref_GameStatus_t GameStatus;
    Ref_HP_t HP;
    Ref_Event_t Event;
    Ref_SupplyAction_t SupplyAction;
    Ref_RobotStatus_t RobotStatus;
    Ref_PowerHeat_t PowerHeat;
    Ref_RobotPos_t Pos;
    Ref_Buff_t Buff;
    Ref_AirSupport_t AirSupport;
    Ref_GotDamage_t GotDamage;
    Ref_Shooting_t Shooting;
    Ref_Allowance_t Allowance;
    Ref_RfidStatus_t RfidStatus;
    Ref_DartClientCmd_t DartClientCmd;
    Ref_GroundRobotPos_t GroundRobotPos;
    Ref_RadarMarking_t RadarMarking;
    Ref_SentryInfo_t SentryInfo;
    Ref_RadarInfo_t RadarInfo;
    uint8_t RobotID_Last;
    uint16_t Chassis_Power_Limit_Last;
    uint8_t Updated_RobotStatus;
    uint8_t isOnline;
} Referee_t;
#pragma pack()

/* 函数声明 */
void Referee_Init(void);
void Referee_Send(Ref_Header_t *header, uint16_t *CRC16);
void Referee_SetExchHeader(Ref_ExchData_Header_t *header);
void Referee_UART_RxCbHandler(uint8_t *Data, uint32_t Len);
void Referee_task(void);
Referee_t *Referee_Point(void);

#endif /* __REFEREE_H */

/*********************************END OF FILE*********************************/