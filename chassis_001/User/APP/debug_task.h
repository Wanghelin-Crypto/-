#ifndef __DEBUG_TASK_H
#define __DEBUG_TASK_H

#include "main.h"
#include "cmsis_os.h"
#include "usart.h"

#define vofa_ch 12

extern float vofa_buf[];

void Debug_task(void);
#endif /* __DEBUG_TASK_H */