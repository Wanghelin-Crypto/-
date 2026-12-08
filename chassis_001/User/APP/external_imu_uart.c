#include "external_imu_uart.h"
#include "../Devices/HiPNUC/hipnuc_decoder.h"
#include <math.h>

#define EXTERNAL_IMU_UART_RING_SIZE 512U
#define EXTERNAL_IMU_UART_RING_MASK (EXTERNAL_IMU_UART_RING_SIZE - 1U)

static uint8_t rx_chunk[EXTERNAL_IMU_UART_RX_CHUNK_SIZE];
static uint8_t rx_ring[EXTERNAL_IMU_UART_RING_SIZE];
static volatile uint16_t ring_head;
static volatile uint16_t ring_tail;
static hipnuc_decoder_t decoder;
static uint8_t decoder_initialized;

hipnuc_data_t ExternalIMU_Data;
volatile uint8_t ExternalIMU_DataReady;
volatile uint32_t ExternalIMU_LastUpdateMs;

HAL_StatusTypeDef ExternalIMU_UART_Start(void)
{
    if (!decoder_initialized) {
        hipnuc_decoder_init(&decoder);
        ExternalIMU_DataReady = 0U;
        decoder_initialized = 1U;
    }
    return HAL_UARTEx_ReceiveToIdle_IT(&huart7, rx_chunk, sizeof(rx_chunk));
}

static HAL_StatusTypeDef send_command(const char *command, uint16_t size)
{
    return HAL_UART_Transmit(&huart7, (uint8_t *)command, size, 100U);
}

HAL_StatusTypeDef ExternalIMU_UART_ConfigureHI91_100Hz(void)
{
    static const char disable_log[] = "LOG DISABLE\r\n";
    static const char set_hi91[] = "LOG HI91 ONTIME 0.01\r\n";
    static const char enable_log[] = "LOG ENABLE\r\n";
    HAL_StatusTypeDef status;

    status = send_command(disable_log, sizeof(disable_log) - 1U);
    if (status != HAL_OK) return status;
    HAL_Delay(20U);

    status = send_command(set_hi91, sizeof(set_hi91) - 1U);
    if (status != HAL_OK) return status;
    HAL_Delay(20U);

    status = send_command(enable_log, sizeof(enable_log) - 1U);
    if (status != HAL_OK) return status;

    return HAL_OK;
}

void ExternalIMU_UART_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    uint16_t i;

    if (uart != &huart7) return;

    for (i = 0; i < size && i < sizeof(rx_chunk); ++i) {
        uint16_t next = (uint16_t)((ring_head + 1U) & EXTERNAL_IMU_UART_RING_MASK);
        if (next == ring_tail) {
            ring_tail = (uint16_t)((ring_tail + 1U) & EXTERNAL_IMU_UART_RING_MASK);
        }
        rx_ring[ring_head] = rx_chunk[i];
        ring_head = next;
    }

    (void)ExternalIMU_UART_Start();
}

void ExternalIMU_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart7) {
        (void)ExternalIMU_UART_Start();
    }
}

uint16_t ExternalIMU_UART_Read(uint8_t *data, uint16_t capacity)
{
    uint16_t count = 0;
    uint32_t primask;

    if (data == NULL || capacity == 0U) return 0U;

    primask = __get_PRIMASK();
    __disable_irq();
    while (count < capacity && ring_tail != ring_head) {
        data[count++] = rx_ring[ring_tail];
        ring_tail = (uint16_t)((ring_tail + 1U) & EXTERNAL_IMU_UART_RING_MASK);
    }
    __set_PRIMASK(primask);
    return count;
}

void ExternalIMU_UART_Process(void)
{
    uint8_t bytes[64];
    uint16_t received;

    while ((received = ExternalIMU_UART_Read(bytes, sizeof(bytes))) != 0U) {
        const uint8_t *input = bytes;
        size_t remaining = received;
        int event;

        do {
            hipnuc_data_t decoded;
            event = hipnuc_decoder_feed(&decoder, &input, &remaining, &decoded);
            if (event == HIPNUC_EV_DATA && decoded.source == HIPNUC_SOURCE_HI91 &&
                (decoded.valid & (HIPNUC_VALID_ACC | HIPNUC_VALID_GYR)) ==
                    (HIPNUC_VALID_ACC | HIPNUC_VALID_GYR) &&
                isfinite(decoded.acc[0]) && isfinite(decoded.acc[1]) && isfinite(decoded.acc[2]) &&
                isfinite(decoded.gyr[0]) && isfinite(decoded.gyr[1]) && isfinite(decoded.gyr[2])) {
                ExternalIMU_Data = decoded;
                ExternalIMU_LastUpdateMs = HAL_GetTick();
                ExternalIMU_DataReady = 1U;
            }
        } while (event != 0);
    }
}

uint8_t ExternalIMU_UART_IsHealthy(void)
{
    return (uint8_t)(ExternalIMU_DataReady &&
        (uint32_t)(HAL_GetTick() - ExternalIMU_LastUpdateMs) <= EXTERNAL_IMU_TIMEOUT_MS);
}
