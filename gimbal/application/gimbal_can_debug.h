#ifndef GIMBAL_CAN_DEBUG_H
#define GIMBAL_CAN_DEBUG_H

#include "main.h"

// Set to 0 to restore the UART6 vision protocol.
#ifndef GIMBAL_UART6_DEBUG
#define GIMBAL_UART6_DEBUG 1
#endif

#if GIMBAL_UART6_DEBUG
void GimbalDebugBoot(void);
void GimbalDebugPoll(void);
void GimbalDebugLoop(void);
void GimbalDebugCanInit(CAN_HandleTypeDef *can, HAL_StatusTypeDef filter,
                       HAL_StatusTypeDef start, HAL_StatusTypeDef notify);
void GimbalDebugRx(CAN_HandleTypeDef *can, HAL_StatusTypeDef status,
                   const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
void GimbalDebugTx(CAN_HandleTypeDef *can, uint32_t id, HAL_StatusTypeDef status,
                   const uint8_t data[8]);
#else
#define GimbalDebugBoot() ((void)0)
#define GimbalDebugPoll() ((void)0)
#define GimbalDebugLoop() ((void)0)
#define GimbalDebugCanInit(can, filter, start, notify) ((void)(filter), (void)(start), (void)(notify))
#define GimbalDebugRx(can, status, header, data) ((void)0)
#define GimbalDebugTx(can, id, status, data) ((void)(status))
#endif

#endif
