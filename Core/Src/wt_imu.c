#include "wt_imu.h"

#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef *sensor_uart;
static UART_HandleTypeDef *host_uart;
static uint8_t rx_byte;
static uint8_t rx_buffer[WT_IMU_RX_CAPACITY];
static uint32_t rx_at[WT_IMU_RX_CAPACITY];
static volatile uint16_t head, tail;
static volatile bool reset_pending;
static volatile bool rearm_pending;
static volatile uint32_t rx_bytes, uart_errors, dropped_bytes, last_error;
static WtImuParser parser;
static uint32_t report_at;
static bool reporting_enabled;

static void ArmReceive(void)
{
    rearm_pending = HAL_UART_Receive_IT(sensor_uart, &rx_byte, 1U) != HAL_OK;
}

HAL_StatusTypeDef WtImu_Init(UART_HandleTypeDef *sensor, UART_HandleTypeDef *host)
{
    sensor_uart = sensor;
    host_uart = host;
    head = tail = 0U;
    reset_pending = rearm_pending = false;
    rx_bytes = uart_errors = dropped_bytes = last_error = 0U;
    WtImuParser_Init(&parser);
    report_at = HAL_GetTick();
    reporting_enabled = true;
    __HAL_UART_CLEAR_FLAG(sensor_uart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(sensor_uart, UART_RXDATA_FLUSH_REQUEST);
    HAL_StatusTypeDef result = HAL_UART_Receive_IT(sensor_uart, &rx_byte, 1U);
    if (result != HAL_OK) rearm_pending = true;
    return result;
}

bool WtImu_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (sensor_uart == NULL || uart != sensor_uart) return false;
    ++rx_bytes;
    uint16_t next = (uint16_t)((head + 1U) % WT_IMU_RX_CAPACITY);
    if (uart->ErrorCode != HAL_UART_ERROR_NONE) {
        reset_pending = true;
        rearm_pending = true;
        /* HAL still needs ErrorCode after RxISR returns to classify ORE/FE.
         * Rearming here would clear it and bypass HAL's error callback. */
        return true;
    } else if (next == tail) {
        ++dropped_bytes;
        reset_pending = true;
    } else {
        rx_buffer[head] = rx_byte;
        rx_at[head] = HAL_GetTick();
        head = next;
    }
    /* Only buffer a byte and rearm here; checksum/conversion/printing run in main. */
    ArmReceive();
    return true;
}

bool WtImu_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (sensor_uart == NULL || uart != sensor_uart) return false;
    ++uart_errors;
    last_error = uart->ErrorCode;
    reset_pending = true;
    (void)HAL_UART_AbortReceive(uart);
    __HAL_UART_CLEAR_FLAG(uart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(uart, UART_RXDATA_FLUSH_REQUEST);
    ArmReceive();
    return true;
}

void WtImu_Process(void)
{
    if (sensor_uart == NULL) return;
    /* This UART uses interrupts only (no DMA). Keep retry atomic against its
     * RX callback; otherwise a failed retry can abort a newly armed receive. */
    uint32_t retry_interrupt_state = __get_PRIMASK();
    __disable_irq();
    if (rearm_pending) {
        (void)HAL_UART_AbortReceive(sensor_uart);
        ++uart_errors;
        reset_pending = true;
        __HAL_UART_CLEAR_FLAG(sensor_uart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
        __HAL_UART_SEND_REQ(sensor_uart, UART_RXDATA_FLUSH_REQUEST);
        ArmReceive();
    }
    __set_PRIMASK(retry_interrupt_state);
    /* Bound work even when bytes arrive continuously. A short critical section
     * prevents error/overflow recovery from joining bytes across a lost byte. */
    for (unsigned i = 0U; i < WT_IMU_RX_CAPACITY; ++i) {
        uint32_t interrupt_state = __get_PRIMASK();
        __disable_irq();
        if (reset_pending) {
            tail = head;
            reset_pending = false;
            /* A lost byte corrupts frame assembly, not the most recent
             * checksum-verified measurement. Never refresh its timestamp.
             * Control stops if no new valid frame arrives within its timeout. */
            WtImuParser_ResetFrame(&parser);
        }
        bool available = tail != head;
        uint8_t byte = 0U;
        uint32_t received_at = 0U;
        if (available) {
            byte = rx_buffer[tail];
            received_at = rx_at[tail];
            tail = (uint16_t)((tail + 1U) % WT_IMU_RX_CAPACITY);
        }
        __set_PRIMASK(interrupt_state);
        if (!available) break;
        (void)WtImuParser_Feed(&parser, byte, received_at);
    }

    if (!reporting_enabled || host_uart == NULL) return;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - report_at) < WT_IMU_REPORT_PERIOD_MS) return;
    report_at = now;
    const WtImuData *data = &parser.data;
    if ((data->valid_mask & 4U) == 0U ||
        (uint32_t)(now - data->received_at[2]) > WT_IMU_FRESH_MS) return;
    /* Z is yaw from the 0x53 angle packet, in degrees (not gyro rad/s).
     * Integer formatting avoids requiring floating-point printf support. */
    float z = data->angle_deg[2];
    int32_t milli = (int32_t)(z * 1000.0f + (z >= 0.0f ? 0.5f : -0.5f));
    uint32_t magnitude = (uint32_t)(milli < 0 ? -milli : milli);
    char text[32];
    int size = snprintf(text, sizeof(text), "Z=%c%lu.%03lu\r\n", milli < 0 ? '-' : '+',
        (unsigned long)(magnitude / 1000U), (unsigned long)(magnitude % 1000U));
    /* Only a fresh Z angle is printed, after Gimbal_Process(), never in an ISR. */
    if (size >= 0 && (size_t)size < sizeof(text)) {
        (void)HAL_UART_Transmit(host_uart, (const uint8_t *)text, (uint16_t)strlen(text), 20U);
    }
}

const WtImuData *WtImu_GetData(void)
{
    return &parser.data;
}

void WtImu_SetReportingEnabled(bool enabled)
{
    reporting_enabled = enabled;
}

bool WtImu_Recovering(void)
{
    return sensor_uart == NULL || reset_pending || rearm_pending;
}

WtImuDiagnostics WtImu_GetDiagnostics(void)
{
    uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    WtImuDiagnostics result = {rx_bytes, uart_errors, dropped_bytes, last_error,
        parser.checksum_errors, parser.data.frames[1], parser.data.frames[2]};
    __set_PRIMASK(interrupt_state);
    return result;
}
