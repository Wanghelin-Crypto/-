#include "rm3508_drv.h"
#include "fdcan.h"

#include "debug_task.h"

#define GM3508_gearbox (268/17.0f)

// RM_Motor_t GM3508_Motor[2];


void rm3508_fbdata(Wheel_Motor_t *motor, uint8_t *rx_data,uint32_t data_len)
{
	if(data_len==FDCAN_DLC_BYTES_8 && rx_data[7] == 0)
	{//返回的数据有8个字节
		motor->para.Angle         = (rx_data[0] << 8) + rx_data[1];
		motor->para.Speed         = (rx_data[2] << 8) + rx_data[3];
		motor->para.TorqueCurrent = (rx_data[4] << 8) + rx_data[5];
		motor->para.Temp          =  rx_data[6];

		// vofa_buf[0] = rx_data[7];

		// clang-format on
		if (motor->para.Angle - motor->para.Angle_Last > 4096) {
			motor->para.Round--;
		} else if (motor->para.Angle - motor->para.Angle_Last < -4096) {
			motor->para.Round++;
		}
		motor->para.Angle_Last = motor->para.Angle;
		motor->para.Speed_rotor_rads = motor_pi * (float)motor->para.Speed / 30.0f; //radps = rpm × (2π) ÷ 60
		motor->para.Speed_rads = motor->para.Speed_rotor_rads / GM3508_gearbox;
	}
	
}

void rm3508_setcurrent(hcan_t* hcan, uint8_t motor_id, int16_t current)
{
	if(motor_id == 1)
	{
		uint16_t bits = (uint16_t)current;
		uint8_t data[8] = {0};
		data[0] = (uint8_t)(bits >> 8);
		data[1] = (uint8_t)bits;
		canx_send_data(hcan, 0x200, data, 8);
	}
}
//最大转矩4.5N
void rm3508_settorque(hcan_t* hcan, uint8_t motor_id, float torque)
{
	float torque_current = torque / (0.3f * (GM3508_gearbox / (3591/187)));
	int16_t set_current = (int16_t)(torque_current / 20 * 16384);
	if (set_current > 15000)
	{
		set_current = 15000;
	}
	if (set_current < -15000)
	{
		set_current = -15000;
	}
	rm3508_setcurrent(hcan, motor_id, set_current);
}

