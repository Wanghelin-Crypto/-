#include "Interaction_task.h"
#include "can_bsp.h"

uint16_t warchdog_time = 0;

void Buzzer(uint32_t Val, uint32_t Time) {
	BSP_Buzzer_Set(Val);
	osDelay(Time);
	BSP_Buzzer_Set(0);
}

void Buzzer_task(void)
{
	
	CAN3_Watchdog_Init();
	osDelay(3500);

	// Chord F
	Buzzer(349.228, 125);   // 523 C5     349.228 F4
	Buzzer(440.000, 125);   // 659 E5     440.000 A4
	Buzzer(523.251, 125);   // 784 G5     523.251 C5
    osDelay(1000);
	while (1) {

		if(CAN3_Watchdog_Get_state() == 1)
        {
            warchdog_time++;
            // CAN3通信超时处理
            Buzzer(300, 125);
            Buzzer(0, 125);
            Buzzer(300, 125);
            Buzzer(0, 125);
        }

		if(warchdog_time > 2)
		{
			warchdog_time = 0;
		}
		osDelay(50);
	}
}