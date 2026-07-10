#include "r2_remote_switch.h"

#include <string.h>

#include "usart.h"

#if R2_REMOTE_SWITCH_ENABLE

/*
 * Handset_Common_9600 wireless protocol:
 *   A5 5A | type | len | payload[len] | crc16_hi | crc16_lo
 * CRC-16/CCITT uses polynomial 0x1021 and initial value 0xFFFF.
 */
#define R2_REMOTE_SWITCH_ID             2U
#define R2_FRAME_SOF1                   0xA5U
#define R2_FRAME_SOF2                   0x5AU
#define R2_FRAME_TYPE_POWER_SET         0x01U
#define R2_FRAME_TYPE_STATUS_REQ        0x02U
#define R2_FRAME_TYPE_STATUS            0x81U
#define R2_FRAME_MAX_PAYLOAD            16U
#define R2_FRAME_MAX_SIZE               (2U + 2U + R2_FRAME_MAX_PAYLOAD + 2U)
#define R2_STATUS_PAYLOAD_SIZE          10U
#define R2_STATUS_EMPTY_DATA_SIZE       8U
#define R2_LINK_TIMEOUT_MS              3000U
#define R2_REPLY_DELAY_MS               50U
#define R2_USART2_TX_TEST_PERIOD_MS     700U

typedef enum {
    R2_RX_WAIT_SOF1 = 0,
    R2_RX_WAIT_SOF2,
    R2_RX_TYPE,
    R2_RX_LEN,
    R2_RX_PAYLOAD,
    R2_RX_CRC_H,
    R2_RX_CRC_L
} R2_RxState_t;

typedef struct {
    R2_RxState_t state;
    uint8_t type;
    uint8_t len;
    uint8_t index;
    uint8_t payload[R2_FRAME_MAX_PAYLOAD];
    uint8_t crc_hi;
} R2_RxContext_t;

static uint8_t r2_uart_rx_dma_buffer[R2_REMOTE_SWITCH_RX_BUFFER_SIZE];
static uint8_t r2_uart_tx_dma_buffer[R2_FRAME_MAX_SIZE];
static R2_RxContext_t r2_rx_context;
static volatile uint8_t r2_actual_enable_state = 0U;
static volatile uint8_t r2_tx_busy = 0U;
static volatile uint8_t r2_status_tx_pending = 0U;
static uint8_t r2_link_seen = 0U;
static uint32_t r2_last_valid_frame_tick = 0U;


/*
 * ========================== R2 USER INTERFACE ==========================
 * Fill in this function with R2-specific code.
 */

/*
 * Apply the requested software switch state to R2 and return the real state.
 * Keep this operation non-blocking. The default implementation only stores
 * the requested state, which is enough for testing the wireless handshake.
 */
static uint8_t R2_UserApplyEnableState(uint8_t requested_state)
{
    /* USER CODE BEGIN R2_APPLY_ENABLE_STATE */

    /* USER CODE END R2_APPLY_ENABLE_STATE */
    return requested_state ? 1U : 0U;
}

/* ======================== END R2 USER INTERFACE ======================== */

static uint16_t r2_crc16(const uint8_t *data, uint8_t length)
{
    uint16_t crc = 0xFFFFU;

    for (uint8_t i = 0U; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

static void r2_rx_reset(void)
{
    r2_rx_context.state = R2_RX_WAIT_SOF1;
    r2_rx_context.type = 0U;
    r2_rx_context.len = 0U;
    r2_rx_context.index = 0U;
    r2_rx_context.crc_hi = 0U;
}

static uint8_t r2_build_frame(uint8_t type,
                              const uint8_t *payload,
                              uint8_t len,
                              uint8_t out[R2_FRAME_MAX_SIZE])
{
    uint16_t crc;

    if (len > R2_FRAME_MAX_PAYLOAD) {
        return 0U;
    }

    out[0] = R2_FRAME_SOF1;
    out[1] = R2_FRAME_SOF2;
    out[2] = type;
    out[3] = len;
    if (len > 0U && payload != NULL) {
        memcpy(&out[4], payload, len);
    }

    crc = r2_crc16(&out[2], (uint8_t)(len + 2U));
    out[4U + len] = (uint8_t)(crc >> 8);
    out[5U + len] = (uint8_t)(crc & 0xFFU);
    return (uint8_t)(len + 6U);
}

static void r2_send_status(void)
{
    uint8_t payload[R2_STATUS_PAYLOAD_SIZE];
    uint8_t frame_len;

    if (r2_tx_busy != 0U) {
        r2_status_tx_pending = 1U;
        return;
    }

    payload[0] = R2_REMOTE_SWITCH_ID;
    payload[1] = r2_actual_enable_state;
    memset(&payload[2], 0, R2_STATUS_EMPTY_DATA_SIZE);

    frame_len = r2_build_frame(R2_FRAME_TYPE_STATUS,
                               payload,
                               R2_STATUS_PAYLOAD_SIZE,
                               r2_uart_tx_dma_buffer);
    if (frame_len == 0U) {
        r2_status_tx_pending = 0U;
        return;
    }

    /* The static buffer remains valid until the DMA completion callback. */
    r2_status_tx_pending = 0U;
    if (HAL_UART_Transmit_DMA(&huart2, r2_uart_tx_dma_buffer, frame_len) == HAL_OK) {
        r2_tx_busy = 1U;
    } else {
        r2_status_tx_pending = 1U;
    }
}

static void r2_handle_valid_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (type == R2_FRAME_TYPE_POWER_SET &&
        len == 2U &&
        payload[0] == R2_REMOTE_SWITCH_ID &&
        payload[1] <= 1U) {
        r2_last_valid_frame_tick = HAL_GetTick();
        r2_link_seen = 1U;
        r2_actual_enable_state = R2_UserApplyEnableState(payload[1]);
        r2_actual_enable_state = r2_actual_enable_state ? 1U : 0U;
        osDelay(R2_REPLY_DELAY_MS);
        r2_send_status();
    } else if (type == R2_FRAME_TYPE_STATUS_REQ &&
               len == 1U &&
               payload[0] == R2_REMOTE_SWITCH_ID) {
        r2_last_valid_frame_tick = HAL_GetTick();
        r2_link_seen = 1U;
        osDelay(R2_REPLY_DELAY_MS);
        r2_send_status();
    }
}

static void r2_rx_push(uint8_t byte)
{
    uint8_t crc_data[2U + R2_FRAME_MAX_PAYLOAD];
    uint16_t received_crc;
    uint16_t calculated_crc;

    switch (r2_rx_context.state) {
    case R2_RX_WAIT_SOF1:
        if (byte == R2_FRAME_SOF1) {
            r2_rx_context.state = R2_RX_WAIT_SOF2;
        }
        break;

    case R2_RX_WAIT_SOF2:
        if (byte == R2_FRAME_SOF2) {
            r2_rx_context.state = R2_RX_TYPE;
        } else {
            r2_rx_reset();
            if (byte == R2_FRAME_SOF1) {
                r2_rx_context.state = R2_RX_WAIT_SOF2;
            }
        }
        break;

    case R2_RX_TYPE:
        r2_rx_context.type = byte;
        r2_rx_context.state = R2_RX_LEN;
        break;

    case R2_RX_LEN:
        if (byte > R2_FRAME_MAX_PAYLOAD) {
            r2_rx_reset();
        } else {
            r2_rx_context.len = byte;
            r2_rx_context.index = 0U;
            r2_rx_context.state = (byte == 0U) ? R2_RX_CRC_H : R2_RX_PAYLOAD;
        }
        break;

    case R2_RX_PAYLOAD:
        r2_rx_context.payload[r2_rx_context.index++] = byte;
        if (r2_rx_context.index >= r2_rx_context.len) {
            r2_rx_context.state = R2_RX_CRC_H;
        }
        break;

    case R2_RX_CRC_H:
        r2_rx_context.crc_hi = byte;
        r2_rx_context.state = R2_RX_CRC_L;
        break;

    case R2_RX_CRC_L:
        crc_data[0] = r2_rx_context.type;
        crc_data[1] = r2_rx_context.len;
        if (r2_rx_context.len > 0U) {
            memcpy(&crc_data[2], r2_rx_context.payload, r2_rx_context.len);
        }

        received_crc = ((uint16_t)r2_rx_context.crc_hi << 8) | byte;
        calculated_crc = r2_crc16(crc_data, (uint8_t)(r2_rx_context.len + 2U));
        if (received_crc == calculated_crc) {
            r2_handle_valid_frame(r2_rx_context.type,
                                  r2_rx_context.payload,
                                  r2_rx_context.len);
        }
        r2_rx_reset();
        break;

    default:
        r2_rx_reset();
        break;
    }
}

static HAL_StatusTypeDef r2_start_uart_receive(void)
{
    HAL_StatusTypeDef status;

    status = HAL_UARTEx_ReceiveToIdle_DMA(&huart2,
                                         r2_uart_rx_dma_buffer,
                                         sizeof(r2_uart_rx_dma_buffer));
    if (status == HAL_OK) {
        __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    }
    return status;
}

void R2_RemoteSwitch_UartRxEventFromISR(uint16_t size)
{
    R2_RemoteSwitchRxMessage_t message;

    message.size = (size <= sizeof(message.data)) ? size : sizeof(message.data);
    if (message.size > 0U && r2SwitchQueueHandle != NULL) {
        memcpy(message.data, r2_uart_rx_dma_buffer, message.size);
        (void)osMessageQueuePut(r2SwitchQueueHandle, &message, 0U, 0U);
    }

    (void)r2_start_uart_receive();
}

void R2_RemoteSwitch_UartTxCompleteFromISR(void)
{
    r2_tx_busy = 0U;
}

void R2_RemoteSwitch_UartErrorFromISR(void)
{
    if (r2_tx_busy != 0U) {
        r2_status_tx_pending = 1U;
    }
    r2_tx_busy = 0U;
    (void)HAL_UART_Abort(&huart2);
    __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_PEF | UART_CLEAR_FEF |
                                  UART_CLEAR_NEF | UART_CLEAR_OREF);
    huart2.ErrorCode = HAL_UART_ERROR_NONE;
    r2_rx_reset();
    (void)r2_start_uart_receive();
}

uint8_t R2_RemoteSwitch_IsEnabled(void)
{
    return r2_actual_enable_state;
}

void StartTask_r2_remote_switch(void *argument)
{
#if !R2_USART2_TX_TEST_ENABLE
    R2_RemoteSwitchRxMessage_t message;
#endif

    (void)argument;
    r2_rx_reset();
    r2_actual_enable_state = R2_UserApplyEnableState(0U);
    r2_actual_enable_state = r2_actual_enable_state ? 1U : 0U;
    r2_last_valid_frame_tick = HAL_GetTick();
    r2_tx_busy = 0U;
    r2_status_tx_pending = 0U;
    (void)r2_start_uart_receive();



#if R2_USART2_TX_TEST_ENABLE
    (void)r2_rx_push;
    /* Valid STATUS frames make the handset LED alternate without a key press. */
    for (;;) {
        r2_actual_enable_state = (uint8_t)!r2_actual_enable_state;
        r2_send_status();
        osDelay(R2_USART2_TX_TEST_PERIOD_MS);
    }
#else
    for (;;) {
        if (osMessageQueueGet(r2SwitchQueueHandle,
                              &message,
                              NULL,
                              20U) == osOK) {

            for (uint16_t i = 0U; i < message.size; ++i) {
                r2_rx_push(message.data[i]);
            }
        }



        if (r2_link_seen != 0U &&
            (uint32_t)(HAL_GetTick() - r2_last_valid_frame_tick) >= R2_LINK_TIMEOUT_MS) {
            r2_link_seen = 0U;
            r2_actual_enable_state = R2_UserApplyEnableState(0U);
            r2_actual_enable_state = r2_actual_enable_state ? 1U : 0U;
        }

        if (r2_status_tx_pending != 0U && r2_tx_busy == 0U) {
            r2_send_status();
        }
    }
#endif
}

#else

void R2_RemoteSwitch_UartRxEventFromISR(uint16_t size)
{
    (void)size;
}

void R2_RemoteSwitch_UartTxCompleteFromISR(void)
{
}

void R2_RemoteSwitch_UartErrorFromISR(void)
{
}

uint8_t R2_RemoteSwitch_IsEnabled(void)
{
    return 1U;
}

void StartTask_r2_remote_switch(void *argument)
{
    (void)argument;
    for (;;) {
        osDelay(1000U);
    }
}

#endif /* R2_REMOTE_SWITCH_ENABLE */
