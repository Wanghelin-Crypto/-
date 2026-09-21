#ifndef __RM3508_DRV_H__
#define __RM3508_DRV_H__

#include "main.h"
#include "can_bsp.h"

#define motor_pi (float)3.1415926

typedef struct
{
	uint8_t CAN_Port;
	uint8_t ID;

	int16_t TorqueCurrent; 	 // 实际转矩电流 I_e ，其中 U_e * I_e = T_e * Ω 
	int16_t Speed;         	 // 转子转速 n (RPM)
	uint16_t Angle;        	 // 转子机械角度 0~8191 (0°~360°)
	uint8_t Temp;          	 // 电机温度

	uint16_t Angle_Last;
    float Speed_rotor_rads;  // 转子转速 Ω (rad/s)
	float Speed_rads;    	 // 输出轴转速 Ω (rad/s)
	int32_t Round;       	 // 转子旋转步路
	int32_t TotalAngle;	 	 // 转子总角度

	int16_t CurrentSetting;  // 电调电流设定值8

}RM_Motor_t;

typedef struct
{
	uint16_t mode;
	float wheel_T;//轮毂电机的输出扭矩，单位为N
	
	RM_Motor_t para;
}Wheel_Motor_t;


void rm3508_fbdata(Wheel_Motor_t *motor, uint8_t *rx_data, uint32_t data_len);
void rm3508_setcurrent(hcan_t* hcan, uint8_t motor_id, int16_t current);
void rm3508_settorque(hcan_t* hcan, uint8_t motor_id, float torque);

#endif /* __RM3508_DRV_H__ */