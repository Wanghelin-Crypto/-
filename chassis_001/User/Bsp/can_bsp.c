#include "can_bsp.h"
#include "fdcan.h"
#include "dm8009_drv.h"
#include "rm3508_drv.h"
#include "string.h"
#include "chassisR_task.h"
#include "dr16_task.h"
#include "SuperCap_task.h"

FDCAN_RxHeaderTypeDef RxHeader1;
uint8_t g_Can1RxData[64];

FDCAN_RxHeaderTypeDef RxHeader2;
uint8_t g_Can2RxData[64];

FDCAN_RxHeaderTypeDef RxHeader3;
uint8_t g_Can3RxData[256];

extern chassis_t chassis_move;

void FDCAN1_Config(void)
{
  FDCAN_FilterTypeDef sFilterConfig;
  /* Configure Rx filter */	
	sFilterConfig.IdType = FDCAN_STANDARD_ID;//扩展ID不接收
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_MASK;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x00000000; // 
  sFilterConfig.FilterID2 = 0x00000000; // 
  if(HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}
		
/* 全局过滤设置 */
/* 接收到消息ID与标准ID过滤不匹配，不接受 */
/* 接收到消息ID与扩展ID过滤不匹配，不接受 */
/* 过滤标准ID远程帧 */ 
/* 过滤扩展ID远程帧 */ 
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }

	/* 开启RX FIFO0的新数据中断 */
  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }
 

  /* Start the FDCAN module */
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
}

void FDCAN2_Config(void)
{
  FDCAN_FilterTypeDef sFilterConfig;
  /* Configure Rx filter */
  sFilterConfig.IdType =  FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_MASK;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x00000000;
  sFilterConfig.FilterID2 = 0x00000000;
  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configure global filter:
     Filter all remote frames with STD and EXT ID
     Reject non matching frames with STD ID and EXT ID */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }

  /* Activate Rx FIFO 0 new message notification on both FDCAN instances */
  if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
}

void FDCAN3_Config(void)
{
  FDCAN_FilterTypeDef sFilterConfig;
  
  /* 配置Rx过滤器：路由到Rx FIFO1（FIFO0已禁用） */
  sFilterConfig.IdType = FDCAN_STANDARD_ID;       // 仅处理标准ID
  sFilterConfig.FilterIndex = 0;                  // CAN3过滤器池索引从0开始
  sFilterConfig.FilterType = FDCAN_FILTER_MASK;   // 掩码过滤模式
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1; // 路由到FIFO1
  sFilterConfig.FilterID1 = 0x00000000;            // 接收所有标准ID（掩码全0）
  sFilterConfig.FilterID2 = 0x00000000;
  if(HAL_FDCAN_ConfigFilter(&hfdcan3, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /* 全局过滤设置：拒绝不匹配的标准/扩展ID，过滤所有远程帧 */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, 
                                   FDCAN_REJECT,    // 不匹配的标准ID：拒绝
                                   FDCAN_REJECT,    // 不匹配的扩展ID：拒绝
                                   FDCAN_FILTER_REMOTE, // 过滤标准ID远程帧
                                   FDCAN_FILTER_REMOTE) // 过滤扩展ID远程帧
                                   != HAL_OK)
  {
    Error_Handler();
  }

  /* 开启RX FIFO1的新数据中断 + Bus-Off中断（CAN3使用FIFO1接收） */
  if (HAL_FDCAN_ActivateNotification(&hfdcan3,
        FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_BUS_OFF, 0) != HAL_OK)
  {
    Error_Handler();
  }

  /* 启动FDCAN3模块 */
  if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
  {
    Error_Handler();
  }
}

uint8_t canx_send_data(FDCAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
	FDCAN_TxHeaderTypeDef TxHeader;

	TxHeader.Identifier = id;                 // CAN ID
  TxHeader.IdType =  FDCAN_STANDARD_ID ;        
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;  
  if(len<=8)	
	{
	  TxHeader.DataLength = len<<16;     // 发送长度：8byte
	}
	else  if(len==12)	
	{
	   TxHeader.DataLength =FDCAN_DLC_BYTES_12;
	}
	else  if(len==16)	
	{
	  TxHeader.DataLength =FDCAN_DLC_BYTES_16;
	
	}
  else  if(len==20)
	{
		TxHeader.DataLength =FDCAN_DLC_BYTES_20;
	}		
	else  if(len==24)	
	{
	 TxHeader.DataLength =FDCAN_DLC_BYTES_24;	
	}else  if(len==48)
	{
	 TxHeader.DataLength =FDCAN_DLC_BYTES_48;
	}else  if(len==64)
   {
		 TxHeader.DataLength =FDCAN_DLC_BYTES_64;
	 }
											
	TxHeader.ErrorStateIndicator =  FDCAN_ESI_ACTIVE;
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;//比特率切换关闭，不适用于经典CAN
  TxHeader.FDFormat =  FDCAN_CLASSIC_CAN;            // CANFD
  TxHeader.TxEventFifoControl =  FDCAN_NO_TX_EVENTS;  
  TxHeader.MessageMarker = 0;//消息标记



   // 发送CAN指令
//  if(HAL_FDCAN_AddMessageToTxFifoQ(hcan, &TxHeader, data) != HAL_OK)
//  {
//        // 发送失败处理
//       Error_Handler();      
//  }
	 HAL_FDCAN_AddMessageToTxFifoQ(hcan, &TxHeader, data);
	 return 0;
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{ 
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
    if(hfdcan->Instance == FDCAN1)
    {
      /* Retrieve Rx messages from RX FIFO0 */
			memset(g_Can1RxData, 0, sizeof(g_Can1RxData));	//接收前先清空数组	
      HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader1, g_Can1RxData);
			
			switch(RxHeader1.Identifier)
			{
        case 3 :dm8009_fbdata(&chassis_move.joint_motor[0], g_Can1RxData,RxHeader1.DataLength);break;
        case 4 :dm8009_fbdata(&chassis_move.joint_motor[1], g_Can1RxData,RxHeader1.DataLength);break;
        case 0x201 :rm3508_fbdata(&chassis_move.wheel_motor[0], g_Can1RxData,RxHeader1.DataLength);break;
				default: break;
			}
	  }
    if(hfdcan->Instance == FDCAN2)
    {
      /* Retrieve Rx messages from RX FIFO0 */
			memset(g_Can2RxData, 0, sizeof(g_Can2RxData));
      HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader2, g_Can2RxData);
			switch(RxHeader2.Identifier)
			{
        case 3 :dm8009_fbdata(&chassis_move.joint_motor[2], g_Can2RxData,RxHeader2.DataLength);break;
        case 4 :dm8009_fbdata(&chassis_move.joint_motor[3], g_Can2RxData,RxHeader2.DataLength);break;
        case 0x201 :rm3508_fbdata(&chassis_move.wheel_motor[1], g_Can2RxData,RxHeader2.DataLength);break;
				default: break;
			}
    }
  }
}


void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
  if((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != RESET)
  {
    if(hfdcan->Instance == FDCAN3)
    {
      /* 循环读取FIFO1中所有待处理报文，最多读 CAN3_FIFO1_MAX_READ 次，防止中断卡死 */
#define CAN3_FIFO1_MAX_READ  14u   /* 与 RxFifo1ElmtsNbr 保持一致 */
      uint8_t read_cnt = 0;

      while ((HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) > 0u)
             && (read_cnt < CAN3_FIFO1_MAX_READ))
      {
        read_cnt++;

        memset(g_Can3RxData, 0, sizeof(g_Can3RxData));
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &RxHeader3, g_Can3RxData) != HAL_OK)
        {
          break;  /* 读取失败则退出，避免死循环 */
        }

        /* 喂狗：每成功读到一帧就更新时间戳 */
        CAN3_Watchdog_Feed();

        SuperCapData_RxCallback(RxHeader3.Identifier, g_Can3RxData);
        /* Only standard data frames may refresh chassis control commands. */
        if (RxHeader3.IdType == FDCAN_STANDARD_ID && RxHeader3.RxFrameType == FDCAN_DATA_FRAME)
        {
          Host_Ctrl_RxCallback(RxHeader3.Identifier, g_Can3RxData, RxHeader3.DataLength);
        }
        // switch(RxHeader3.Identifier)
        // {
        //   case 0x400 :host_ctrl_modefbdata(&host_ctrl, g_Can3RxData,RxHeader3.DataLength);break;
        //   case 0x411 :host_ctrl_speedfbdata(&host_ctrl, g_Can3RxData,RxHeader3.DataLength);break;
        //   default: break;
        // }
      }
    }
  }
}


/* CAN3看门狗相关变量 */
volatile uint32_t can3_last_rx_time = 0;  // CAN3最后接收时间戳
volatile uint8_t can3_watchdog_flag = 0;  // CAN3看门狗标志位

/**
 * @brief CAN3看门狗初始化
 * @note 需要在系统初始化时调用此函数
 */
void CAN3_Watchdog_Init(void)
{
    can3_last_rx_time = HAL_GetTick();  // 初始化为当前系统时间
    can3_watchdog_flag = 0;             // 清除看门狗标志
}

/**
 * @brief 喂狗函数
 * @note 在每次CAN3接收到报文时调用此函数
 */
void CAN3_Watchdog_Feed(void)
{
    can3_last_rx_time = HAL_GetTick();  // 更新最后接收时间
    can3_watchdog_flag = 0;              // 清除看门狗标志
}

/**
 * @brief 检查CAN3看门狗状态
 * @return uint8_t 看门狗标志位：0-正常，1-超时
 * @note 需要在主循环中定期调用此函数（例如每10ms）
 */
uint8_t CAN3_Watchdog_Check(void)
{
    uint32_t current_time = HAL_GetTick();
    static uint32_t last_restart_time = 0;

    /* 检查是否超过100ms未收到CAN3报文 */
    if ((current_time - can3_last_rx_time) > 100)
    {
        can3_watchdog_flag = 1;  // 设置看门狗超时标志

        // /* 超时且距离上次重启超过3秒，则重启CAN3 */
        // if ((current_time - last_restart_time) > 3000)
        // {
        //     CAN3_Restart();
        //     last_restart_time = current_time;
        //     can3_watchdog_flag = 0;
        //     can3_last_rx_time = current_time;
        // }
    }

    return can3_watchdog_flag;
}

uint8_t CAN3_Watchdog_Get_state(void)
{
  return can3_watchdog_flag;
}


/**
 * @brief CAN3重启函数
 * @note 仅复位CAN3本身，不走HAL_FDCAN_DeInit，避免影响CAN1/CAN2的公共时钟
 */
void CAN3_Restart(void)
{
    /* 1. 关闭CAN3中断，防止重启过程中触发回调 */
    HAL_NVIC_DisableIRQ(FDCAN3_IT0_IRQn);

    /* 2. 停止CAN3（不调DeInit，不碰共享时钟，CAN1/2不受影响）*/
    HAL_FDCAN_Stop(&hfdcan3);

    /* 3. 短暂等待总线恢复（Bus-Off恢复需要128×11个位时间）*/
    osDelay(10);

    /* 4. 重置HAL handle状态（绕过MspDeInit，只重置State字段）*/
    hfdcan3.State = HAL_FDCAN_STATE_RESET;

    /* 5. 重新初始化CAN3底层寄存器（MspInit里计数器>1不会重复操作时钟）*/
    MX_FDCAN3_Init();

    /* 6. 重新配置过滤器、中断并启动 */
    FDCAN3_Config();

    /* 7. 恢复CAN3中断 */
    HAL_NVIC_EnableIRQ(FDCAN3_IT0_IRQn);

    /* 8. 重新初始化看门狗 */
    CAN3_Watchdog_Init();
}

// /**
//  * @brief FDCAN Bus-Off中断回调（CAN3进入Bus-Off时自动重启）
//  * @note  HAL_FDCAN_ErrorStatusCallback由HAL在Bus-Off事件时调用
//  */
// void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
// {
//     if (hfdcan->Instance == FDCAN3)
//     {
//         if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != RESET)
//         {
//             /* CAN3进入Bus-Off，立即重启 */
//             CAN3_Restart();
//         }
//     }
// }
