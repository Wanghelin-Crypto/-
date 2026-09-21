#ifndef __INTERACTION_TASK_H
#define __INTERACTION_TASK_H

#include "main.h"
#include "cmsis_os.h"
#include "bsp_buzzer.h"
#include "voltage_task.h"

void Buzzer(uint32_t Val, uint32_t Time);
void Buzzer_task(void);

#endif /* __INTERACTION_TASK_H */