#include "voltage_task.h"
#include "BSP_Buzzer.h"

uint16_t adc_val[2];
float vbus;
uint8_t low_power;

void Voltage_task(void)
{
    
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_val,2);

    low_power = 0;
    osDelay(1000);
    while (1)
    {
        vbus = (adc_val[0]*3.3f/65535)*11.0f;
        // if(vbus < 22.2f)
        // {
        //     low_power = 1;
        // }

        vofa_buf[vofa_ch-2] = vbus;
        osDelay(500);
    }
    
}