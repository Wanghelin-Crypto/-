/**
 * @file Referee_Protocol.h
 * @brief RM裁判系统通信通信协议 v1.6.1
 * @attention
 * @hardware
 * @version 1.6.1-alpha
 * @date 2024-03-24
 * @author he
 * @copyright Copyright (c) LNPU TCN
 *
 */
#ifndef __REFEREE_PROTOCOL_H
#define __REFEREE_PROTOCOL_H

#include <stdint.h>


#define Ref_SOF (0xA5)  // 帧头固定值

#define Referee_CMDID_Len  (sizeof(((Ref_t *)0)->CMD_ID))
#define Referee_Header_Len (sizeof(Ref_Header_t) + Referee_CMDID_Len)
#define Referee_CRC16_Len  (2)

#define Ref_CMDID_GameStatus       (0x0001)  // Len=  11，比赛状态数据，固定以 1Hz 频率发送
#define Ref_CMDID_GameResult       (0x0002)  // Len=   1，比赛结果数据，比赛结束触发发送
#define Ref_CMDID_HP               (0x0003)  // Len=  32，机器人血量数据，固定以 3Hz 频率发送
// #define Ref_CMDID_DartStatus       (0x0004)  // Len=   3，飞镖发射状态，飞镖发射后发送  // 已删除
// #define Ref_CMDID_AI_Buff          (0x0005)  // Len=  11，人工智能挑战赛加成与惩罚状态，1Hz 周期发送  // 已删除
#define Ref_CMDID_Event            (0x0101)  // Len=   4，场地事件数据，固定以 1Hz 频率发送
#define Ref_CMDID_SupplyAction     (0x0102)  // Len=   4，补给站动作标识数据，补给站弹丸释放时触发发送
// #define Ref_CMDID_SupplyReq        (0x0103)  // Len=   2，请求补给站补弹数据，由参赛队发送，上限 10Hz。（RM 对抗赛尚未开放）  // 已删除
#define Ref_CMDID_Warning          (0x0104)  // Len=   3，裁判警告数据，己方判罚/判负时触发发送，其余时间以 1Hz 频率发送
#define Ref_CMDID_DartInfo         (0x0105)  // Len=   3，飞镖发射相关数据，固定以 1Hz 频率发送
#define Ref_CMDID_RobotStatus      (0x0201)  // Len=  13，机器人状态数据，10Hz 周期发
#define Ref_CMDID_PowerHeat        (0x0202)  // Len=  16，实时底盘功率和枪口热量数据，固定以 10Hz 频率发送
#define Ref_CMDID_RobotPos         (0x0203)  // Len=  16，机器人位置数据，固定以 1Hz 频率发送
#define Ref_CMDID_Buff             (0x0204)  // Len=   6，机器人增益数据，固定以 3Hz 频率发
#define Ref_CMDID_AirSupport       (0x0205)  // Len=   2，空中支援时间数据，固定以 1Hz 频率发送，仅空中机器人可接收
#define Ref_CMDID_GotDamage        (0x0206)  // Len=   1，伤害状态数据，伤害发生后发送
#define Ref_CMDID_Shooting         (0x0207)  // Len=   7，实时射击数据，弹丸发射后发送
#define Ref_CMDID_Allowance        (0x0208)  // Len=   6，允许发弹量，固定以 10Hz 频率发送
#define Ref_CMDID_RfidState        (0x0209)  // Len=   4，机器人 RFID 模块状态，固定以 3Hz 频率发送
#define Ref_CMDID_DartClientCmd    (0x020A)  // Len=   6，飞镖选手端指令数据，固定以 3Hz 频率发送
#define Ref_CMDID_GroundRobotPos   (0x020B)  // Len=  40，地面机器人位置数据，固定以 1Hz 频率发送
#define Ref_CMDID_RadarMarking     (0x020C)  // Len=   6，雷达标记进度数据，固定以 1Hz 频率发送
#define Ref_CMDID_SentryInfo       (0x020D)  // Len=   4，哨兵自主决策信息同步，固定以 1Hz 频率发送
#define Ref_CMDID_RadarInfo        (0x020E)  // Len=   1，雷达自主决策信息同步，固定以 1Hz 频率发送
#define Ref_CMDID_ExchData         (0x0301)  // Len<=128，机器人间交互数据，发送方触发发送，上限 10Hz
#define Ref_CMDID_VTM_CustomCtrler (0x0302)  // Len<= 30，自定义控制器与机器人交互数据，发送方触发发送，频率上限为 30Hz
#define Ref_CMDID_MapToRobot       (0x0303)  // Len=  15，选手端小地图交互数据，选手端触发发送
#define Ref_CMDID_VTM_KbdData      (0x0304)  // Len=  12，键盘、鼠标信息，通过图传串口发送
#define Ref_CMDID_RadarMapping     (0x0305)  // Len=  10，选手端小地图接收雷达数据，频率上限为 10Hz
// #define Ref_CMDID_CustomCtrlerToClient (0x0306)  // Len=  10，自定义控制器与选手端交互数据，发送方触发发送，频率上限为 30Hz，非机器人处理
#define Ref_CMDID_SentryMapping    (0x0307)  // Len= 103，选手端小地图接收哨兵数据，频率上限为 1Hz
#define Ref_CMDID_CustomInfo       (0x0308)  // Len=  34，选手端小地图接收机器人数据，频率上限为 3Hz

/* 机器人 ID 红方 */
#define Ref_RobotID_R_Hero       (1)   // 机器人 ID 红1 英雄
#define Ref_RobotID_R_Engineer   (2)   // 机器人 ID 红2 工程
#define Ref_RobotID_R_Infantry1  (3)   // 机器人 ID 红3 步兵1
#define Ref_RobotID_R_Infantry2  (4)   // 机器人 ID 红4 步兵2
#define Ref_RobotID_R_Infantry3  (5)   // 机器人 ID 红5 步兵3
#define Ref_RobotID_R_Drone      (6)   // 机器人 ID 红6 无人机
#define Ref_RobotID_R_Sentry     (7)   // 机器人 ID 红7 哨兵
#define Ref_RobotID_R_Radar      (9)   // 机器人 ID 红方 雷达
#define Ref_RobotID_R_Outpost    (10)  // 机器人 ID 红方 前哨站
#define Ref_RobotID_R_Base       (11)  // 机器人 ID 红方 基地
/* 机器人 ID 蓝方 */
#define Ref_RobotID_B_Hero       (101)  // 机器人 ID 蓝1 英雄
#define Ref_RobotID_B_Engineer   (102)  // 机器人 ID 蓝2 工程
#define Ref_RobotID_B_Infantry1  (103)  // 机器人 ID 蓝3 步兵1
#define Ref_RobotID_B_Infantry2  (104)  // 机器人 ID 蓝4 步兵2
#define Ref_RobotID_B_Infantry3  (105)  // 机器人 ID 蓝5 步兵3
#define Ref_RobotID_B_Drone      (106)  // 机器人 ID 蓝6 无人机
#define Ref_RobotID_B_Sentry     (107)  // 机器人 ID 蓝7 哨兵
#define Ref_RobotID_B_Radar      (109)  // 机器人 ID 蓝方 雷达
#define Ref_RobotID_B_Outpost    (110)  // 机器人 ID 蓝方 前哨站
#define Ref_RobotID_B_Base       (111)  // 机器人 ID 蓝方 基地
/* 客户端 ID 红方 */
#define Ref_ClientID_R_Hero      (0x0101)  // 客户端 ID 红1 英雄
#define Ref_ClientID_R_Engineer  (0x0102)  // 客户端 ID 红2 工程
#define Ref_ClientID_R_Infantry1 (0x0103)  // 客户端 ID 红3 步兵1
#define Ref_ClientID_R_Infantry2 (0x0104)  // 客户端 ID 红4 步兵2
#define Ref_ClientID_R_Infantry3 (0x0105)  // 客户端 ID 红5 步兵3
#define Ref_ClientID_R_Drone     (0x0106)  // 客户端 ID 红6 无人机
/* 客户端 ID 蓝方 */
#define Ref_ClientID_B_Hero      (0x0165)  // 客户端 ID 蓝1 英雄
#define Ref_ClientID_B_Engineer  (0x0166)  // 客户端 ID 蓝2 工程
#define Ref_ClientID_B_Infantry1 (0x0167)  // 客户端 ID 蓝3 步兵1
#define Ref_ClientID_B_Infantry2 (0x0168)  // 客户端 ID 蓝4 步兵2
#define Ref_ClientID_B_Infantry3 (0x0169)  // 客户端 ID 蓝5 步兵3
#define Ref_ClientID_B_Drone     (0x016A)  // 客户端 ID 蓝6 无人机

/* 0x0301 子 ID */
#define Ref_ExchID_DelGraphic     (0x0100)  // Len=6+  2，选手端删除图形
#define Ref_ExchID_Draw1          (0x0101)  // Len=6+ 15，选手端绘制一个图形
#define Ref_ExchID_Draw2          (0x0102)  // Len=6+ 30，选手端绘制二个图形
#define Ref_ExchID_Draw5          (0x0103)  // Len=6+ 75，选手端绘制五个图形
#define Ref_ExchID_Draw7          (0x0104)  // Len=6+105，选手端绘制七个图形
#define Ref_ExchID_DrawChar       (0x0110)  // Len=6+ 45，选手端绘制字符图形
#define Ref_ExchID_SentryDecision (0x0120)  // Len=6+  4，哨兵自主决策指令
#define Ref_ExchID_RadarDecision  (0x0121)  // Len=6+  1，雷达自主决策指令
/* 0x0200~0x02FF x≤113 机器人之间通信 */

/* 图形操作 */
#define Ref_Graphic_OType_NULL     (0)  // 空操作
#define Ref_Graphic_OType_Add      (1)  // 增加
#define Ref_Graphic_OType_Modify   (2)  // 修改
#define Ref_Graphic_OType_Del      (3)  // 删除
/* 图形类型 */
#define Ref_Graphic_GType_Line     (0)  // 直线
#define Ref_Graphic_GType_Rect     (1)  // 矩形
#define Ref_Graphic_GType_Circle   (2)  // 整圆
#define Ref_Graphic_GType_Elliptic (3)  // 椭圆
#define Ref_Graphic_GType_Arc      (4)  // 圆弧
#define Ref_Graphic_GType_Float    (5)  // 浮点数
#define Ref_Graphic_GType_Int      (6)  // 整型数
#define Ref_Graphic_GType_Char     (7)  // 字符
/* 颜色 */
#define Ref_Graphic_Color_RedBule  (0)  // 红蓝主色
#define Ref_Graphic_Color_Yellow   (1)  // 黄色
#define Ref_Graphic_Color_Green    (2)  // 绿色
#define Ref_Graphic_Color_Orange   (3)  // 橙色
#define Ref_Graphic_Color_Purple   (4)  // 紫红色
#define Ref_Graphic_Color_Pink     (5)  // 粉色
#define Ref_Graphic_Color_Cyan     (6)  // 青色
#define Ref_Graphic_Color_Black    (7)  // 黑色
#define Ref_Graphic_Color_White    (8)  // 白色

/* CRC16 查表 */
static const uint16_t CRC16_TAB[256] = {
    0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF,
    0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E,
    0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876,
    0x2102, 0x308B, 0x0210, 0x1399, 0x6726, 0x76AF, 0x4434, 0x55BD,
    0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
    0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C,
    0xBDCB, 0xAC42, 0x9ED9, 0x8F50, 0xFBEF, 0xEA66, 0xD8FD, 0xC974,
    0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB,
    0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3,
    0x5285, 0x430C, 0x7197, 0x601E, 0x14A1, 0x0528, 0x37B3, 0x263A,
    0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
    0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9,
    0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5, 0xA96A, 0xB8E3, 0x8A78, 0x9BF1,
    0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738,
    0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70,
    0x8408, 0x9581, 0xA71A, 0xB693, 0xC22C, 0xD3A5, 0xE13E, 0xF0B7,
    0x0840, 0x19C9, 0x2B52, 0x3ADB, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
    0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036,
    0x18C1, 0x0948, 0x3BD3, 0x2A5A, 0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E,
    0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5,
    0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD,
    0xB58B, 0xA402, 0x9699, 0x8710, 0xF3AF, 0xE226, 0xD0BD, 0xC134,
    0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
    0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3,
    0x4A44, 0x5BCD, 0x6956, 0x78DF, 0x0C60, 0x1DE9, 0x2F72, 0x3EFB,
    0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232,
    0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A,
    0xE70E, 0xF687, 0xC41C, 0xD595, 0xA12A, 0xB0A3, 0x8238, 0x93B1,
    0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
    0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330,
    0x7BC7, 0x6A4E, 0x58D5, 0x495C, 0x3DE3, 0x2C6A, 0x1EF1, 0x0F78
};

#pragma pack(1)

/* 帧头结构体 */
typedef struct {
    uint8_t SOF;      /* 帧头，固定值 0xA5 */
    uint16_t DataLen; /* 数据帧中 data 的长度 */
    uint8_t Seq;      /* 包序号 */
    uint8_t CRC8;     /* 帧头 CRC8 校验 */
} Ref_Header_t;

/* 帧结构体 */
typedef struct {
    Ref_Header_t Header;
    uint16_t CMD_ID;      /* 命令码 ID */
    uint8_t Data[1];      /* 数据 */
} Ref_t;

/* 比赛状态数据 0x0001 */
typedef struct {
    uint8_t GameType : 4;
    uint8_t GameStage : 4;
    uint16_t StageRemainTime;
    uint64_t SyncTimeStamp;
} Ref_GameStatus_t;

/* 比赛结果数据 0x0002 */
typedef struct {
    uint8_t Winner;
} Ref_GameResult_t;

/* 血量数据 0x0003 */
typedef struct {
    uint16_t R1_HP;
    uint16_t R2_HP;
    uint16_t R3_HP;
    uint16_t R4_HP;
    uint16_t R5_HP;
    uint16_t R7_HP;
    uint16_t R_Outpost_HP;
    uint16_t R_Base_HP;
    uint16_t B1_HP;
    uint16_t B2_HP;
    uint16_t B3_HP;
    uint16_t B4_HP;
    uint16_t B5_HP;
    uint16_t B7_HP;
    uint16_t B_Outpost_HP;
    uint16_t B_Base_HP;
} Ref_HP_t;

/* 事件数据 0x0101 */
typedef struct {
    uint32_t EventType;
} Ref_Event_t;

/* 补给动作数据 0x0102 */
typedef struct {
    uint8_t Reserved;
    uint8_t Supply_Robot_ID;
    uint8_t Supply_Projectile_Step;
    uint8_t Supply_Projectile_Num;
} Ref_SupplyAction_t;

/* 警告数据 0x0104 */
typedef struct {
    uint8_t Level;
    uint8_t Foul_Robot_ID;
    uint8_t Count;
} Ref_Warning_t;

/* 飞镖信息数据 0x0105 */
typedef struct {
    uint8_t Dart_RemainingTime;
    uint16_t Dart_Info;
} Ref_DartInfo_t;

/* 机器人状态数据 0x0201 */
typedef struct {
		uint8_t Robot_ID;
		uint8_t Robot_Level;
		uint16_t Current_HP;
		uint16_t Max_HP;
		uint16_t Shooter_Barrel_Cooling_Value;
		uint16_t Shooter_Barrel_Heat_Limit;
		uint16_t Chassis_Power_Limit;
		uint8_t PowerManagement_Gimbal_Output : 1;
		uint8_t PowerManagement_Chassis_Output : 1;
		uint8_t PowerManagement_Shooter_Output : 1;
} Ref_RobotStatus_t;  // 0x0201

/* 功率热量数据 0x0202 */
typedef struct {
  uint16_t reserved; 
  uint16_t reserved1; 
  float reserved2; 
  uint16_t buffer_energy; 
  uint16_t shooter_17mm_barrel_heat; 
  uint16_t shooter_42mm_barrel_heat; 
} Ref_PowerHeat_t;  // 0x0202	

/* 机器人位置数据 0x0203 */
typedef struct {
    float Ref_X;
    float Ref_Y;
    float Angle;
} Ref_RobotPos_t;

/* 增益数据 0x0204 */
typedef struct {
    uint8_t Recovery_Buff;
    uint8_t Colling_Buff;
    uint8_t Defence_Buff;
    uint8_t Vulnerability_Buff;
    uint16_t Attack_Buff;
} Ref_Buff_t;

/* 空中支援数据 0x0205 */
typedef struct {
    uint8_t Airforce_Status;
    uint8_t Time_Remain;
} Ref_AirSupport_t;

/* 受到伤害数据 0x0206 */
typedef struct {
    uint8_t Armor_ID : 4;
    uint8_t DamageType : 4;
} Ref_GotDamage_t;

/* 射击数据 0x0207 */
typedef struct {
    uint8_t Bullet_Type;
    uint8_t Shooter_ID;
    uint8_t Bullet_Freq;
    float Bullet_Speed;
} Ref_Shooting_t;

/* 剩余子弹数据 0x0208 */
typedef struct {
    uint16_t Bullet_17mm;
    uint16_t Bullet_42mm;
    uint16_t Coin;
} Ref_Allowance_t;

/* RFID状态数据 0x0209 */
typedef struct {
    uint32_t RfidStatus;
} Ref_RfidStatus_t;

/* 飞镖客户端命令数据 0x020A */
typedef struct {
    uint8_t Dart_launch_opening_status;
    uint8_t Reserved;
    uint16_t Target_change_time;
    uint16_t Operate_launch_cmd_time;
} Ref_DartClientCmd_t;

/* 地面机器人位置数据 0x020B */
typedef struct {
    float Hero_X;
    float Hero_Y;
    float Engineer_X;
    float Engineer_Y;
    float Standard_3_X;
    float Standard_3_Y;
    float Standard_4_X;
    float Standard_4_Y;
    float Standard_5_X;
    float Standard_5_Y;
} Ref_GroundRobotPos_t;

/* 雷达标记数据 0x020C */
typedef struct {
    uint8_t Marking_Hero;
    uint8_t Marking_Engineer;
    uint8_t Marking_Standard_3;
    uint8_t Marking_Standard_4;
    uint8_t Marking_Standard_5;
    uint8_t Marking_Sentry;
} Ref_RadarMarking_t;

/* 哨兵信息数据 0x020D */
typedef struct {
    uint32_t Sentry_Info;
} Ref_SentryInfo_t;

/* 雷达信息数据 0x020E */
typedef struct {
    uint32_t Radar_Info;
} Ref_RadarInfo_t;

/* 交换数据头 0x0301 */
typedef struct {
    uint16_t Data_CMD_ID;
    uint16_t Sender_ID;
    uint16_t Receiver_ID;
} Ref_ExchData_Header_t;

/* 图形删除结构体 */
typedef struct {
    uint8_t Operate_Type;
    uint8_t Layer;
} Ref_GraphicDelete_t;

/* 图形结构体 */
typedef struct {
		uint8_t Graphic_Index[3];
		union {
				struct {
						uint32_t Operate_Type : 3;
						uint32_t Graphic_Type : 3;
						uint32_t Layer : 4;
						uint32_t Color : 4;
						uint32_t Details_A : 9;  // Start_Angle
						uint32_t Details_B : 9;  // End_Angle
				};
				uint32_t Config1;
		};
		union {
				struct {
						uint32_t Width : 10;
						uint32_t Start_X : 11;
						uint32_t Start_Y : 11;
				};
				uint32_t Config2;
		};
		union {
				struct {
						uint32_t Details_C : 10;
						uint32_t Details_D : 11;
						uint32_t Details_E : 11;
				};
				uint32_t Config3;
		};
} Ref_Graphic_t;

/* 删除图形数据 0x0301 0x0100 */
typedef struct {
    Ref_ExchData_Header_t ExchHeader;
    Ref_GraphicDelete_t DelGraphic;
} Ref_ExchData_DelGraphic_t;

/* 单个图形数据 0x0301 0x0101 */
typedef struct {
    Ref_ExchData_Header_t ExchHeader;
    Ref_Graphic_t Graphic;
} Ref_ExchData_Graphic_t;

/* 两个图形数据 0x0301 0x0102 */
typedef struct {
    Ref_ExchData_Header_t ExchHeader;
    Ref_Graphic_t Graphic[2];
} Ref_ExchData_Graphic2_t;

/* 五个图形数据 0x0301 0x0103 */
typedef struct {
    Ref_ExchData_Header_t ExchHeader;
    Ref_Graphic_t Graphic[5];
} Ref_ExchData_Graphic5_t;

/* 七个图形数据 0x0301 0x0104 */
typedef struct {
    Ref_ExchData_Header_t ExchHeader;
    Ref_Graphic_t Graphic[7];
} Ref_ExchData_Graphic7_t;

/* 字符串图形数据 0x0301 0x0110 */
typedef struct {
    Ref_ExchData_Header_t ExchHeader;
    Ref_Graphic_t Graphic;
    uint8_t str[30];
} Ref_ExchData_String_t;

/* 哨兵决策数据 0x0301 0x0120 */
typedef struct {
    uint32_t SentryDecision;
} Ref_SentryDecision_t;

/* 雷达决策数据 0x0301 0x0121 */
typedef struct {
    uint32_t RadarDecision;
} Ref_RadarDecision_t;

/* 雷达地图数据 0x0305 */
typedef struct {
    uint16_t Target_RobotID;
    float Target_Pos_X;
    float Target_Pos_Y;
} Ref_RadarMaping_t;

/* 哨兵地图数据 0x0307 */
typedef struct {
    uint8_t Intention;
    uint16_t Start_Pos_X;
    uint16_t Start_Pos_Y;
    int8_t Delta_X[49];
    int8_t Delta_Y[49];
    uint16_t Sender_ID;
} Ref_SentryMaping_t;

/* 自定义信息数据 0x0308 */
typedef struct {
    uint16_t Sender_ID;
    uint16_t Receiver_ID;
    uint8_t User_Data[30];
} Ref_CustomInfo_t;

#pragma pack()

/* 函数声明 */
uint8_t Get_CRC8(uint8_t *Data, uint32_t Length);
uint16_t Get_CRC16(uint8_t *Data, uint32_t Length);
uint8_t Ref_CheckCRC_Header(Ref_Header_t *header);
uint8_t Ref_CheckCRC_Frame(Ref_t *frame);
void Ref_CalcCRC_Header(Ref_Header_t *header);
void Ref_CalcCRC_Frame(uint8_t *SOF, uint16_t Data_Len, uint16_t *CRC16);
uint16_t Ref_GetClientFromRobot(uint8_t RobotID);

#endif /* __REFEREE_PROTOCOL_H */

/*********************************END OF FILE*********************************/