/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "INS_task.h"
#include "chassisR_task.h"
#include "chassisL_task.h"
#include "observe_task.h"
#include "debug_task.h"
#include "voltage_task.h"
#include "Interaction_task.h"
#include "dr16_task.h"
#include "SuperCap_task.h"
#include "Referee.h"
#include "Client_UI_Backend.h"
#include "Client_UI.h"
#include "Client_UI_Backend_JL.h"
#include "Client_UI_JL.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
osMutexId uart10_mutexHandle;
/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId INS_TASKHandle;
osThreadId CHASSISR_TASKHandle;
osThreadId CHASSISL_TASKHandle;
osThreadId OBSERVE_TASKHandle;
osThreadId PS2_TASKHandle;
osThreadId DEBUG_TASKHandle;
osThreadId VOLTAGE_TASKHandle;
osThreadId BUZZER_TASKHandle;
osThreadId LED_TASKHandle;
osThreadId SUPERCAP_TASKHandle;
osThreadId REFEREE_TASKHandle;
osThreadId UI_BACKEND_TASKHandle;
osThreadId UI_TASKHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void INS_Task(void const * argument);
void ChassisR_Task(void const * argument);
void ChassisL_Task(void const * argument);
void OBSERVE_Task(void const * argument);
void PS2_Task(void const * argument);
void Debug_Task(void const * argument);
void Voltage_Task(void const * argument);
void Buzzer_Task(void const * argument);
void LED_Task(void const * argument);
void SuperCap_Task(void const * argument);
void Referee_Task(void const * argument);
void UI_Backend_Task(void const * argument);
void UI_Task(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  osMutexDef(uart10_mutex);
  uart10_mutexHandle = osMutexCreate(osMutex(uart10_mutex));
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of INS_TASK */
  osThreadDef(INS_TASK, INS_Task, osPriorityRealtime, 0, 512);
  INS_TASKHandle = osThreadCreate(osThread(INS_TASK), NULL);

  /* definition and creation of CHASSISR_TASK */
  osThreadDef(CHASSISR_TASK, ChassisR_Task, osPriorityAboveNormal, 0, 512);
  CHASSISR_TASKHandle = osThreadCreate(osThread(CHASSISR_TASK), NULL);

  /* definition and creation of CHASSISL_TASK */
  osThreadDef(CHASSISL_TASK, ChassisL_Task, osPriorityAboveNormal, 0, 512);
  CHASSISL_TASKHandle = osThreadCreate(osThread(CHASSISL_TASK), NULL);

  /* definition and creation of OBSERVE_TASK */
  osThreadDef(OBSERVE_TASK, OBSERVE_Task, osPriorityHigh, 0, 512);
  OBSERVE_TASKHandle = osThreadCreate(osThread(OBSERVE_TASK), NULL);

  /* definition and creation of PS2_TASK */
  osThreadDef(PS2_TASK, PS2_Task, osPriorityAboveNormal, 0, 128);
  PS2_TASKHandle = osThreadCreate(osThread(PS2_TASK), NULL);

  /* definition and creation of DEBUG_TASK */
  osThreadDef(DEBUG_TASK, Debug_Task, osPriorityNormal, 0, 512);
  DEBUG_TASKHandle = osThreadCreate(osThread(DEBUG_TASK), NULL);

  /* definition and creation of VOLTAGE_TASK */
  osThreadDef(VOLTAGE_TASK, Voltage_Task, osPriorityBelowNormal, 0, 128);
  VOLTAGE_TASKHandle = osThreadCreate(osThread(VOLTAGE_TASK), NULL);

  /* definition and creation of BUZZER_TASK */
  osThreadDef(BUZZER_TASK, Buzzer_Task, osPriorityBelowNormal, 0, 256);
  BUZZER_TASKHandle = osThreadCreate(osThread(BUZZER_TASK), NULL);

  /* definition and creation of LED_TASK */
  osThreadDef(LED_TASK, LED_Task, osPriorityBelowNormal, 0, 256);
  LED_TASKHandle = osThreadCreate(osThread(LED_TASK), NULL);

  /* definition and creation of SUPERCAP_TASK */
  osThreadDef(SUPERCAP_TASK, SuperCap_Task, osPriorityNormal, 0, 512);
  SUPERCAP_TASKHandle = osThreadCreate(osThread(SUPERCAP_TASK), NULL);

  /* definition and creation of REFEREE_TASK */
  osThreadDef(REFEREE_TASK, Referee_Task, osPriorityNormal, 0, 1024);
  REFEREE_TASKHandle = osThreadCreate(osThread(REFEREE_TASK), NULL);

  /* definition and creation of UI_BACKEND_TASK */
  osThreadDef(UI_BACKEND_TASK, UI_Backend_Task, osPriorityNormal, 0, 1024);
  UI_BACKEND_TASKHandle = osThreadCreate(osThread(UI_BACKEND_TASK), NULL);

  /* definition and creation of UI_TASK */
  osThreadDef(UI_TASK, UI_Task, osPriorityNormal, 0, 1024);
  UI_TASKHandle = osThreadCreate(osThread(UI_TASK), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_INS_Task */
/**
* @brief Function implementing the ins_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_INS_Task */
void INS_Task(void const * argument)
{
  /* USER CODE BEGIN INS_Task */

  /* Infinite loop */
  for(;;)
  {
    INS_task();		
  }
  /* USER CODE END INS_Task */
}

/* USER CODE BEGIN Header_ChassisR_Task */
/**
* @brief Function implementing the CHASSISR_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ChassisR_Task */
void ChassisR_Task(void const * argument)
{
  /* USER CODE BEGIN ChassisR_Task */
  /* Infinite loop */
  for(;;)
  {
    ChassisR_task();
    //osDelay(1);
  }
  /* USER CODE END ChassisR_Task */
}

/* USER CODE BEGIN Header_ChassisL_Task */
/**
* @brief Function implementing the CHASSISL_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ChassisL_Task */
void ChassisL_Task(void const * argument)
{
  /* USER CODE BEGIN ChassisL_Task */
  /* Infinite loop */
  for(;;)
  {
    ChassisL_task();
    //osDelay(1);
  }
  /* USER CODE END ChassisL_Task */
}

/* USER CODE BEGIN Header_OBSERVE_Task */
/**
* @brief Function implementing the OBSERVE_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_OBSERVE_Task */
void OBSERVE_Task(void const * argument)
{
  /* USER CODE BEGIN OBSERVE_Task */
  /* Infinite loop */
  for(;;)
  {
    Observe_task();
  }
  /* USER CODE END OBSERVE_Task */
}

/* USER CODE BEGIN Header_PS2_Task */
/**
* @brief Function implementing the PS2_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_PS2_Task */
void PS2_Task(void const * argument)
{
  /* USER CODE BEGIN PS2_Task */
  /* Infinite loop */
  for(;;)
  {
    // pstwo_task();
    DR16_task();
  }
  /* USER CODE END PS2_Task */
}

/* USER CODE BEGIN Header_Debug_Task */
/**
* @brief Function implementing the DEBUG_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Debug_Task */
void Debug_Task(void const * argument)
{
  /* USER CODE BEGIN Debug_Task */
  /* Infinite loop */
  for(;;)
  {
    Debug_task();
  }
  /* USER CODE END Debug_Task */
}

/* USER CODE BEGIN Header_Voltage_Task */
/**
* @brief Function implementing the VOLTAGE_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Voltage_Task */
void Voltage_Task(void const * argument)
{
  /* USER CODE BEGIN Voltage_Task */
  /* Infinite loop */
  for(;;)
  {
    Voltage_task();
  }
  /* USER CODE END Voltage_Task */
}

/* USER CODE BEGIN Header_Buzzer_Task */
/**
* @brief Function implementing the BUZZER_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Buzzer_Task */
void Buzzer_Task(void const * argument)
{
  /* USER CODE BEGIN Buzzer_Task */
  /* Infinite loop */
  for(;;)
  {
    Buzzer_task();
  }
  /* USER CODE END Buzzer_Task */
}

/* USER CODE BEGIN Header_LED_Task */
/**
* @brief Function implementing the LED_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_LED_Task */
void LED_Task(void const * argument)
{
  /* USER CODE BEGIN LED_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END LED_Task */
}

/* USER CODE BEGIN Header_SuperCap_Task */
/**
* @brief Function implementing the SUPERCAP_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_SuperCap_Task */
void SuperCap_Task(void const * argument)
{
  /* USER CODE BEGIN SuperCap_Task */
  /* Infinite loop */
  for(;;)
  {
    SuperCap_task();
  }
  /* USER CODE END SuperCap_Task */
}

/* USER CODE BEGIN Header_Referee_Task */
/**
* @brief Function implementing the REFEREE_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Referee_Task */
void Referee_Task(void const * argument)
{
  /* USER CODE BEGIN Referee_Task */
  /* Infinite loop */
  for(;;)
  {
    Referee_task();
  }
  /* USER CODE END Referee_Task */
}

/* USER CODE BEGIN Header_UI_Backend_Task */
/**
* @brief Function implementing the UI_BACKEND_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_UI_Backend_Task */
void UI_Backend_Task(void const * argument)
{
  /* USER CODE BEGIN UI_Backend_Task */
  /* Infinite loop */
  for(;;)
  {
    // UI_Backend_task();
    JLUI_Backend_Task();
  }
  /* USER CODE END UI_Backend_Task */
}

/* USER CODE BEGIN Header_UI_Task */
/**
* @brief Function implementing the UI_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_UI_Task */
void UI_Task(void const * argument)
{
  /* USER CODE BEGIN UI_Task */
  /* Infinite loop */
  for(;;)
  {
    // UI_task();
    JLUI_UI_Task();
  }
  /* USER CODE END UI_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
