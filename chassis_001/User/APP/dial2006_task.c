#include "dial2006_task.h"

#include "cmsis_os.h"
#include "fdcan.h"
#include "rm3508_drv.h"

void Dial2006_Task(void const *argument)
{
    (void)argument;

    for (;;)
    {
        /* A repeated current command is required by DJI ESCs. */
        rm3508_setcurrent(&DIAL2006_CAN_HANDLE,
                          DIAL2006_MOTOR_ID,
                          DIAL2006_CURRENT);
        osDelay(DIAL2006_PERIOD_MS);
    }
}
