/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "protocol_crc.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define HC13_UART_HANDLE           huart3
#define HC13_UART_INSTANCE         USART3
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/*
 * Wireless frame format shared by handset and car:
 *   A5 5A | type | len | payload[len] | crc16_hi | crc16_lo
 * CRC16 is calculated over type, len and payload only.
 * SWITCH_ID selects which remote switch this handset controls.
 */
#define FRAME_SOF1                 0xA5U
#define FRAME_SOF2                 0x5AU
#define SWITCH_ID                  5U
#define FRAME_TYPE_POWER_SET       0x01U
#define FRAME_TYPE_STATUS_REQ      0x02U
#define FRAME_TYPE_STATUS          0x81U
#define FRAME_MAX_PAYLOAD          16U
#define FRAME_MAX_SIZE             (2U + 2U + FRAME_MAX_PAYLOAD + 2U)

#define POWER_RESEND_INTERVAL_MS   100U
#define POWER_CONFIRM_TIMEOUT_MS   1500U
#define STATUS_POLL_INTERVAL_MS    1000U
#define BUTTON_DEBOUNCE_MS         300U
#define LED_PENDING_BLINK_MS       150U
#define HMI_TX_BUF_SIZE            256U
#define HMI_TX_TIMEOUT_MS          20U
#define CURVE_MAX_VAL              255.0f
#define WAVEFORM1_HEIGHT_VAL       200.0f
#define WAVEFORM2_HEIGHT_VAL       239.0f

/* One-byte UART receiver state machine. It lets the ISR resync after noise. */
typedef enum {
    FRAME_RX_WAIT_SOF1 = 0,
    FRAME_RX_WAIT_SOF2,
    FRAME_RX_TYPE,
    FRAME_RX_LEN,
    FRAME_RX_PAYLOAD,
    FRAME_RX_CRC_H,
    FRAME_RX_CRC_L
} FrameRxState_t;

typedef struct {
    FrameRxState_t state;
    uint8_t type;
    uint8_t len;
    uint8_t index;
    uint8_t payload[FRAME_MAX_PAYLOAD];
    uint8_t crc_hi;
} FrameRxContext_t;

float current_I = 0.0f;
float temperature_T = 0.0f;
float voltage_VIN = 0.0f;
float voltage_VOUT = 0.0f;
float power = 0.0f;
uint32_t adc_value = 0;
uint8_t battery_level = 0;

const char* pages[] = {"main", "waveform1", "waveform2"};
uint8_t current_page = 0;
uint8_t power_switch_state = 0;
uint8_t desired_power_state = 0;
uint8_t confirmed_power_state = 0;
uint8_t power_cmd_seq = 0;
uint8_t pending_power_cmd_seq = 0;
uint8_t hmi_page_update_pending = 0;

/* Flags written by interrupts and consumed in the main loop. */
volatile uint8_t adc_ready_flag = 0;
volatile uint8_t power_key_event = 0;
volatile int8_t page_key_event = 0;
volatile uint8_t uart1_tx_busy = 0;
volatile uint8_t hc13_handshake_req = 0;
volatile uint8_t status_frame_ready = 0;

// 我写的
volatile HAL_StatusTypeDef hc13_last_tx_ret;
volatile uint8_t hc13_last_frame[FRAME_MAX_SIZE];
volatile uint8_t hc13_last_frame_len;

uint8_t hc13_rx_byte = 0;
uint8_t status_frame_payload[FRAME_MAX_PAYLOAD];
uint8_t status_frame_len = 0;
FrameRxContext_t hc13_rx_ctx = {0};

/* Timers for button debounce, power-command retry and status polling. */
uint32_t lasttime = 0;
uint32_t hc13_handshake_timeout = 0;
uint32_t hc13_handshake_start_tick = 0;
uint32_t status_poll_tick = 0;
uint32_t hmi_page_changed_tick = 0;
uint32_t led_blink_tick = 0;
uint8_t led_blink_state = 0;
char hmi_tx_buf[HMI_TX_BUF_SIZE];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void send_to_hmi(void);
static uint8_t send_hmi_cmd(const char *buf);

static void protocol_rx_reset(FrameRxContext_t *ctx)
{
    ctx->state = FRAME_RX_WAIT_SOF1;
    ctx->type = 0;
    ctx->len = 0;
    ctx->index = 0;
    ctx->crc_hi = 0;
}

/* Build a CRC-protected wireless frame. Header bytes are not included in CRC. */
static uint8_t protocol_build_frame(uint8_t type, const uint8_t *payload, uint8_t len, uint8_t *out)
{
    uint16_t crc;

    if (len > FRAME_MAX_PAYLOAD) return 0;

    out[0] = FRAME_SOF1;
    out[1] = FRAME_SOF2;
    out[2] = type;
    out[3] = len;
    if (len > 0U && payload != 0) {
        memcpy(&out[4], payload, len);
    }

    crc = Protocol_CRC16(&out[2], (uint8_t)(len + 2U));
    out[4U + len] = (uint8_t)(crc >> 8);
    out[5U + len] = (uint8_t)(crc & 0xFFU);

    return (uint8_t)(6U + len);
}

/* HC13_UART_HANDLE is connected to the HC-13 wireless module. */
static uint8_t hc13_send_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[FRAME_MAX_SIZE];
    uint8_t frame_len = protocol_build_frame(type, payload, len, frame);

    if (frame_len == 0U) return 0;
    //return (HAL_UART_Transmit(&HC13_UART_HANDLE, frame, frame_len, 20) == HAL_OK);
    // uint8_t frame[FRAME_MAX_SIZE];
    // uint8_t frame_len;
    //
    // frame_len = protocol_build_frame(type, payload, len, frame);
    //
    // if (frame_len == 0U)
    // {
    //     return 0;
    // }
    //
    // memcpy((void*)hc13_last_frame, frame, frame_len);
    // hc13_last_frame_len = frame_len;
    //
    hc13_last_tx_ret = HAL_UART_Transmit(&HC13_UART_HANDLE, frame, frame_len, 20);

    return (hc13_last_tx_ret == HAL_OK);
}

/* Only validated STATUS frames are copied out for main-loop processing. */
static void hc13_handle_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (type == FRAME_TYPE_STATUS && len == 11U && payload[0] == SWITCH_ID) {
        memcpy(status_frame_payload, payload, len);
        status_frame_len = len;
        status_frame_ready = 1;
    }
}

/* Push one byte from the UART ISR into the frame parser. */
static void protocol_rx_push(FrameRxContext_t *ctx, uint8_t byte)
{
    uint8_t crc_buf[2U + FRAME_MAX_PAYLOAD];
    uint16_t rx_crc;
    uint16_t calc_crc;

    switch (ctx->state) {
    case FRAME_RX_WAIT_SOF1:
        if (byte == FRAME_SOF1) ctx->state = FRAME_RX_WAIT_SOF2;
        break;

    case FRAME_RX_WAIT_SOF2:
        if (byte == FRAME_SOF2) {
            ctx->state = FRAME_RX_TYPE;
        } else {
            protocol_rx_reset(ctx);
            if (byte == FRAME_SOF1) ctx->state = FRAME_RX_WAIT_SOF2;
        }
        break;

    case FRAME_RX_TYPE:
        ctx->type = byte;
        ctx->state = FRAME_RX_LEN;
        break;

    case FRAME_RX_LEN:
        if (byte > FRAME_MAX_PAYLOAD) {
            protocol_rx_reset(ctx);
        } else {
            ctx->len = byte;
            ctx->index = 0;
            ctx->state = (byte == 0U) ? FRAME_RX_CRC_H : FRAME_RX_PAYLOAD;
        }
        break;

    case FRAME_RX_PAYLOAD:
        ctx->payload[ctx->index++] = byte;
        if (ctx->index >= ctx->len) ctx->state = FRAME_RX_CRC_H;
        break;

    case FRAME_RX_CRC_H:
        ctx->crc_hi = byte;
        ctx->state = FRAME_RX_CRC_L;
        break;

    case FRAME_RX_CRC_L:
        crc_buf[0] = ctx->type;
        crc_buf[1] = ctx->len;
        if (ctx->len > 0U) memcpy(&crc_buf[2], ctx->payload, ctx->len);

        rx_crc = ((uint16_t)ctx->crc_hi << 8) | byte;
        calc_crc = Protocol_CRC16(crc_buf, (uint8_t)(ctx->len + 2U));
        /* Bad CRC means this frame was hit by noise; drop it and resync. */
        if (rx_crc == calc_crc) {
            hc13_handle_frame(ctx->type, ctx->payload, ctx->len);
        }
        protocol_rx_reset(ctx);
        break;

    default:
        protocol_rx_reset(ctx);
        break;
    }
}

static void HC13_StartReceive(void)
{
    // HAL_StatusTypeDef hc13_rx_start_ret;
    // hc13_rx_start_ret = HAL_UART_Receive_IT(&HC13_UART_HANDLE, &hc13_rx_byte, 1);
    HAL_UART_Receive_IT(&HC13_UART_HANDLE, &hc13_rx_byte, 1);
}

/* UART errors such as ORE stop reception on STM32F1; clear and restart here. */
static void HC13_RestartAfterError(void)
{
    HAL_UART_AbortReceive(&HC13_UART_HANDLE);
    __HAL_UART_CLEAR_PEFLAG(&HC13_UART_HANDLE);
    __HAL_UART_CLEAR_FEFLAG(&HC13_UART_HANDLE);
    __HAL_UART_CLEAR_NEFLAG(&HC13_UART_HANDLE);
    __HAL_UART_CLEAR_OREFLAG(&HC13_UART_HANDLE);
    __HAL_UART_CLEAR_IDLEFLAG(&HC13_UART_HANDLE);
    HC13_UART_HANDLE.ErrorCode = HAL_UART_ERROR_NONE;
    protocol_rx_reset(&hc13_rx_ctx);
    HC13_StartReceive();
}

/* Keep the UART ISR short: parse one byte, restart one-byte reception. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{

    if (huart->Instance == HC13_UART_INSTANCE) {
        protocol_rx_push(&hc13_rx_ctx, hc13_rx_byte);
        HC13_StartReceive();
    }
}

static uint8_t next_power_cmd_seq(void)
{
    power_cmd_seq++;
    if (power_cmd_seq == 0U) {
        power_cmd_seq = 1U;
    }
    return power_cmd_seq;
}

static void led_show_confirmed(uint8_t state)
{
    power_switch_state = state ? 1U : 0U;
    led_blink_state = power_switch_state;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, power_switch_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void led_start_pending(uint32_t now)
{
    led_blink_state = 1U;
    led_blink_tick = now;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
}

static void led_process(void)
{
    uint32_t now;

    if (!hc13_handshake_req) return;

    now = HAL_GetTick();
    if ((uint32_t)(now - led_blink_tick) >= LED_PENDING_BLINK_MS) {
        led_blink_tick = now;
        led_blink_state = (uint8_t)!led_blink_state;
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, led_blink_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

/* Send the current target power state to the car side. */
static void send_power_command(void)
{
    uint8_t payload[3];

    payload[0] = SWITCH_ID;
    payload[1] = pending_power_cmd_seq;
    payload[2] = desired_power_state;
    hc13_send_frame(FRAME_TYPE_POWER_SET, payload, 3U);
    hc13_handshake_timeout = HAL_GetTick();
}

/*
 * Power key policy:
 * - idle: toggle from the last confirmed car state and start confirmation wait
 * - waiting: do not toggle again; just resend the same target
 * - timeout: return UI to the last confirmed state and allow a new command
 * POWER_RESEND_INTERVAL_MS leaves RX/TX turnaround time for half-duplex modules.
 */
static void power_command_process(void)
{
    uint32_t now = HAL_GetTick();

    if (power_key_event) {
        power_key_event = 0;

        if (!hc13_handshake_req) {
            desired_power_state = (uint8_t)!confirmed_power_state;
            power_switch_state = desired_power_state;
            pending_power_cmd_seq = next_power_cmd_seq();
            hc13_handshake_req = 1;
            hc13_handshake_start_tick = now;
            led_start_pending(now);
        }
        send_power_command();
    }

    if (hc13_handshake_req &&
        (uint32_t)(now - hc13_handshake_start_tick) >= POWER_CONFIRM_TIMEOUT_MS) {
        hc13_handshake_req = 0;
        desired_power_state = confirmed_power_state;
        pending_power_cmd_seq = 0;
        led_show_confirmed(confirmed_power_state);
        return;
    }

    if (hc13_handshake_req &&
        (uint32_t)(now - hc13_handshake_timeout) >= POWER_RESEND_INTERVAL_MS) {
        send_power_command();
    }
}

/* Poll telemetry only when no power command is waiting for confirmation. */
static void status_poll_process(void)
{
    uint32_t now = HAL_GetTick();

    if (hc13_handshake_req) return;

    if ((uint32_t)(now - status_poll_tick) >= STATUS_POLL_INTERVAL_MS) {
        uint8_t payload[1] = {SWITCH_ID};
        hc13_send_frame(FRAME_TYPE_STATUS_REQ, payload, 1U);
        status_poll_tick = now;
    }
}

static int16_t unpack_be_i16(const uint8_t *buf)
{
    return (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
}

/*
 * STATUS payload:
 *   [0]    switch id
 *   [1]    echoed command sequence
 *   [2]    real car-side output state
 *   [3:4] current * 10, big-endian int16
 *   [5:6] temperature * 10, big-endian int16
 *   [7:8] VIN * 10, big-endian int16
 *   [9:10] VOUT * 10, big-endian int16
 *
 * During handshake, old STATUS frames must not overwrite the LED/UI.
 */
static void process_status_frame(void)
{
    uint8_t payload[FRAME_MAX_PAYLOAD];
    uint8_t len;

    __disable_irq();
    if (!status_frame_ready) {
        __enable_irq();
        return;
    }
    len = status_frame_len;
    memcpy(payload, status_frame_payload, len);
    status_frame_ready = 0;
    __enable_irq();

    if (len != 11U || payload[0] != SWITCH_ID) return;

    uint8_t status_cmd_seq = payload[1];
    uint8_t real_power_state = payload[2] ? 1U : 0U;
    current_I = (float)unpack_be_i16(&payload[3]) / 10.0f;
    temperature_T = (float)unpack_be_i16(&payload[5]) / 10.0f;
    voltage_VIN = (float)unpack_be_i16(&payload[7]) / 10.0f;
    voltage_VOUT = (float)unpack_be_i16(&payload[9]) / 10.0f;
    power = current_I * voltage_VIN;

    if (hc13_handshake_req) {
        /* Ignore stale status until the car echoes this command and reports the requested state. */
        if (status_cmd_seq == pending_power_cmd_seq && real_power_state == desired_power_state) {
            hc13_handshake_req = 0;
            confirmed_power_state = real_power_state;
            pending_power_cmd_seq = 0;
            led_show_confirmed(confirmed_power_state);
        }
    } else {
        /* Normal polling state: UI follows the confirmed car-side state. */
        desired_power_state = real_power_state;
        confirmed_power_state = real_power_state;
        led_show_confirmed(confirmed_power_state);
    }

    send_to_hmi();
}

static uint8_t map_to_curve(float value, float max_val)
{
    if (value <= 0.0f) return 0;
    if (value >= max_val) return (uint8_t)CURVE_MAX_VAL;
    return (uint8_t)(value / max_val * CURVE_MAX_VAL);
}

/* Send screen commands by DMA. If the screen UART is busy, skip this refresh. */
static uint8_t send_hmi_buffer(const char *buf, uint16_t len)
{
    if (len == 0U || len > HMI_TX_BUF_SIZE) return 0;
    if (uart1_tx_busy || huart1.gState != HAL_UART_STATE_READY) return 0;

    memcpy(hmi_tx_buf, buf, len);
    uart1_tx_busy = 1;
    if (HAL_UART_Transmit_DMA(&huart1, (uint8_t*)hmi_tx_buf, len) != HAL_OK) {
        HAL_UART_AbortTransmit(&huart1);
        uart1_tx_busy = 0;
        return 0;
    }

    return 1;
}

static uint8_t send_hmi_cmd(const char *buf)
{
    return send_hmi_buffer(buf, (uint16_t)strlen(buf));
}

static void hmi_send_cmd_slow(const char *cmd)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)cmd, (uint16_t)strlen(cmd), 100);
    HAL_Delay(10);
}

/* Refresh only the current page widgets to keep HMI traffic bounded. */
// 虚拟浮点数显示 (假设vvs1=1，即一位小数，则电流可发送*10)
// 用户需根据屏幕实际vvs1调整乘数。这里两位小数，是100
static void send_to_hmi(void)
{
    char buffer[64];

    if ((uint32_t)(HAL_GetTick() - hmi_page_changed_tick) < 100U) {
        return;
    }

    if (current_page == 1U) {
        /*
         * waveform1 高度 201 像素，所以按 0~200 映射
         */
        int current_scaled = (int)(current_I * WAVEFORM1_HEIGHT_VAL) / 120;
        int voltage_scaled = (int)(voltage_VIN * WAVEFORM1_HEIGHT_VAL) / 30;
        int power_scaled   = (int)(power * WAVEFORM1_HEIGHT_VAL) / 3600;

        sprintf(buffer, "add s0.id,0,%d\xff\xff\xff", current_scaled);
        hmi_send_cmd_slow(buffer);

        sprintf(buffer, "add s0.id,1,%d\xff\xff\xff", voltage_scaled);
        hmi_send_cmd_slow(buffer);

        sprintf(buffer, "add s0.id,2,%d\xff\xff\xff", power_scaled);
        hmi_send_cmd_slow(buffer);

        sprintf(buffer, "x0.val=%d\xff\xff\xff", (int)(current_I * 100.0f));
        hmi_send_cmd_slow(buffer);

        sprintf(buffer, "x1.val=%d\xff\xff\xff", (int)(voltage_VIN * 100.0f));
        hmi_send_cmd_slow(buffer);

        sprintf(buffer, "x2.val=%d\xff\xff\xff", (int)(power * 100.0f));
        hmi_send_cmd_slow(buffer);
    }
    else if (current_page == 2U) {
        /*
         * waveform2 高度 240 像素，所以按 0~239 映射
         */
        int temperature_scaled = (int)(temperature_T * WAVEFORM2_HEIGHT_VAL) / 200;
        int vout_scaled        = (int)(voltage_VOUT * WAVEFORM2_HEIGHT_VAL) / 30;

        sprintf(buffer, "add s0.id,0,%d\xff\xff\xff", temperature_scaled);
        hmi_send_cmd_slow(buffer);

        sprintf(buffer, "add s0.id,1,%d\xff\xff\xff", vout_scaled);
        hmi_send_cmd_slow(buffer);

        sprintf(buffer, "x0.val=%d\xff\xff\xff", (int)(temperature_T * 100.0f));
        hmi_send_cmd_slow(buffer);

        sprintf(buffer, "x1.val=%d\xff\xff\xff", (int)(voltage_VOUT * 100.0f));
        hmi_send_cmd_slow(buffer);
    }
}

/* Page keys are converted to screen commands in the main loop, not in EXTI. */
static void page_command_process(void)
{
    int8_t delta = page_key_event;
    char buf[50];

    if (delta != 0) {
        page_key_event = 0;
        if (delta > 0) {
            current_page = (current_page < 2U) ? (uint8_t)(current_page + 1U) : 0U;
        } else {
            current_page = (current_page > 0U) ? (uint8_t)(current_page - 1U) : 2U;
        }
        hmi_page_update_pending = 1;
    }

    if (hmi_page_update_pending) {
        sprintf(buf, "page %s\xff\xff\xff", pages[current_page]);
        if (send_hmi_cmd(buf)) {
            hmi_page_update_pending = 0;
            hmi_page_changed_tick = HAL_GetTick();
        }
    }
}

/* USART1 TX-complete belongs to the serial screen DMA sender. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uart1_tx_busy = 0;
    }
}

/* Recover wireless RX and screen TX from UART error conditions. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == HC13_UART_INSTANCE) {
        HC13_RestartAfterError();
    } else if (huart->Instance == USART1) {
        HAL_UART_AbortTransmit(&huart1);
        uart1_tx_busy = 0;
    }
}

/* Handset battery ADC is sampled periodically by TIM3. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1) {
        adc_ready_flag = 1;
    }
}

/* Timer interrupt only starts ADC DMA; conversion work stays in the main loop. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        HAL_ADC_Start_DMA(&hadc1, (uint32_t*)&adc_value, 1);
    }
}

/* EXTI must stay non-blocking: debounce and record button events only. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - lasttime) < BUTTON_DEBOUNCE_MS) return;
    lasttime = now;

    if (GPIO_Pin == GPIO_PIN_14) {
        page_key_event = -1;
    } else if (GPIO_Pin == GPIO_PIN_13) {
        page_key_event = 1;
    } else if (GPIO_Pin == GPIO_PIN_15) {
        power_key_event = 1;
    }
}

/* Map measured battery voltage to the picture IDs used by the TJC screen. */
static uint8_t calculate_battery_level(float voltage)
{
    if (voltage >= 4.0f)      return 12;
    else if (voltage >= 3.8f) return 11;
    else if (voltage >= 3.6f) return 10;
    else if (voltage >= 3.4f) return 9;
    else if (voltage >= 3.2f) return 8;
    else                      return 7;
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  protocol_rx_reset(&hc13_rx_ctx);
  HC13_StartReceive();
  HAL_TIM_Base_Start_IT(&htim3);
  hmi_page_update_pending = 1;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    page_command_process();
    power_command_process();
    status_poll_process();
    process_status_frame();
    led_process();

    if (adc_ready_flag) {
        char buf[40];
        float adc_voltage = adc_value * 3.3f / 4095.0f;
        float battery_voltage = adc_voltage * 1.6517f;

        HAL_ADC_Stop_DMA(&hadc1);
        battery_level = calculate_battery_level(battery_voltage);
        if (current_page == 0U) {
            sprintf(buf, "p2.pic=%d\xff\xff\xff", battery_level);
            send_hmi_cmd(buf);
        }
        adc_ready_flag = 0;
    }

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
