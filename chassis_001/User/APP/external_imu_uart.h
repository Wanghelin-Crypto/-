#ifndef EXTERNAL_IMU_UART_H
#define EXTERNAL_IMU_UART_H

#include "usart.h"
#include "../Devices/HiPNUC/hipnuc_data.h"

#define EXTERNAL_IMU_ENABLED 1U
#define EXTERNAL_IMU_TIMEOUT_MS 100U

#define EXTERNAL_IMU_UART_RX_CHUNK_SIZE 128U

HAL_StatusTypeDef ExternalIMU_UART_Start(void);
HAL_StatusTypeDef ExternalIMU_UART_ConfigureHI91_100Hz(void);
void ExternalIMU_UART_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size);
void ExternalIMU_UART_ErrorCallback(UART_HandleTypeDef *uart);
uint16_t ExternalIMU_UART_Read(uint8_t *data, uint16_t capacity);
void ExternalIMU_UART_Process(void);
uint8_t ExternalIMU_UART_IsHealthy(void);

extern hipnuc_data_t ExternalIMU_Data;
extern volatile uint8_t ExternalIMU_DataReady;
extern volatile uint32_t ExternalIMU_LastUpdateMs;

#endif
