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
/*
 * Wireless frame format shared by handset and car:
 *   A5 5A | type | len | payload[len] | crc16_hi | crc16_lo
 * CRC16 is calculated over type, len and payload only.
 * SWITCH_ID selects which remote switch this car-side board belongs to.
 */
#define FRAME_SOF1                 0xA5U
#define FRAME_SOF2                 0x5AU
#define SWITCH_ID                  10U
#define POWER_OUTPUT_GPIO_Port     GPIOC
#define POWER_OUTPUT_Pin           GPIO_PIN_13
#define USART1_TX_TEST_MODE        0U
#define USART1_TX_TEST_PERIOD_MS   1000U
#define FRAME_TYPE_POWER_SET       0x01U
#define FRAME_TYPE_STATUS_REQ      0x02U
#define FRAME_TYPE_STATUS          0x81U
#define FRAME_MAX_PAYLOAD          16U
#define FRAME_MAX_SIZE             (2U + 2U + FRAME_MAX_PAYLOAD + 2U)

#if USART1_TX_TEST_MODE
#define USART1_TX_TEST_UNUSED      __attribute__((unused))
#else
#define USART1_TX_TEST_UNUSED
#endif

/* One-byte UART receiver state machine. It can resync after noise or CRC loss. */
typedef enum
{
    FRAME_RX_WAIT_SOF1 = 0,
    FRAME_RX_WAIT_SOF2,
    FRAME_RX_TYPE,
    FRAME_RX_LEN,
    FRAME_RX_PAYLOAD,
    FRAME_RX_CRC_H,
    FRAME_RX_CRC_L
} FrameRxState_t;

typedef struct
{
    FrameRxState_t state;
    uint8_t type;
    uint8_t len;
    uint8_t index;
    uint8_t payload[FRAME_MAX_PAYLOAD];
    uint8_t crc_hi;
} FrameRxContext_t;

volatile uint16_t adc_value[4];
float adc_true[4];
float adc_averages[4];
volatile uint8_t flag_adc = 0;
volatile uint8_t command_frame_ready = 0;
volatile uint8_t uart1_tx_busy = 0;
volatile uint8_t status_tx_pending = 0;
/* power_output_state mirrors POWER_OUTPUT_Pin and is returned in every STATUS frame. */
uint8_t power_output_state = 0;
uint8_t uart1_rx_byte = 0;
uint8_t command_frame_type = 0;
uint8_t command_frame_len = 0;
uint8_t command_frame_payload[FRAME_MAX_PAYLOAD];
uint8_t tx_buf[FRAME_MAX_SIZE];
FrameRxContext_t uart1_rx_ctx = {0};

#if USART1_TX_TEST_MODE
uint32_t usart1_tx_test_tick = 0;
uint32_t usart1_tx_test_count = 0;
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Reset the parser to search for the next frame header. */
static void protocol_rx_reset(FrameRxContext_t* ctx)
{
    ctx->state = FRAME_RX_WAIT_SOF1;
    ctx->type = 0;
    ctx->len = 0;
    ctx->index = 0;
    ctx->crc_hi = 0;
}

/* Build a CRC-protected wireless frame. Header bytes are not included in CRC. */
static uint8_t protocol_build_frame(uint8_t type, const uint8_t* payload, uint8_t len, uint8_t* out)
{
    uint16_t crc;

    if (len > FRAME_MAX_PAYLOAD) return 0;

    out[0] = FRAME_SOF1;
    out[1] = FRAME_SOF2;
    out[2] = type;
    out[3] = len;
    if (len > 0U && payload != 0)
    {
        memcpy(&out[4], payload, len);
    }

    crc = Protocol_CRC16(&out[2], (uint8_t)(len + 2U));
    out[4U + len] = (uint8_t)(crc >> 8);
    out[5U + len] = (uint8_t)(crc & 0xFFU);

    return (uint8_t)(6U + len);
}

/* Valid frames are copied out of the ISR path for main-loop processing. */
static void car_handle_frame(uint8_t type, const uint8_t* payload, uint8_t len)
{
    if ((type == FRAME_TYPE_POWER_SET && len == 2U && payload[0] == SWITCH_ID) ||
        (type == FRAME_TYPE_STATUS_REQ && len == 1U && payload[0] == SWITCH_ID))
    {
        command_frame_type = type;
        command_frame_len = len;
        if (len > 0U) memcpy(command_frame_payload, payload, len);
        command_frame_ready = 1;
    }
}

/* Push one byte from USART1 RX into the frame parser. */
static void protocol_rx_push(FrameRxContext_t* ctx, uint8_t byte)
{
    uint8_t crc_buf[2U + FRAME_MAX_PAYLOAD];
    uint16_t rx_crc;
    uint16_t calc_crc;

    switch (ctx->state)
    {
    case FRAME_RX_WAIT_SOF1:
        if (byte == FRAME_SOF1) ctx->state = FRAME_RX_WAIT_SOF2;
        break;

    case FRAME_RX_WAIT_SOF2:
        if (byte == FRAME_SOF2)
        {
            ctx->state = FRAME_RX_TYPE;
        }
        else
        {
            protocol_rx_reset(ctx);
            if (byte == FRAME_SOF1) ctx->state = FRAME_RX_WAIT_SOF2;
        }
        break;

    case FRAME_RX_TYPE:
        ctx->type = byte;
        ctx->state = FRAME_RX_LEN;
        break;

    case FRAME_RX_LEN:
        if (byte > FRAME_MAX_PAYLOAD)
        {
            protocol_rx_reset(ctx);
        }
        else
        {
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
        /* Bad CRC means the frame was corrupted; drop it and keep listening. */
        if (rx_crc == calc_crc)
        {
            car_handle_frame(ctx->type, ctx->payload, ctx->len);
        }
        protocol_rx_reset(ctx);
        break;

    default:
        protocol_rx_reset(ctx);
        break;
    }
}

/* TIM3 periodically starts one ADC DMA scan of four channels. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    if (htim->Instance == TIM3)
    {
        HAL_ADC_Stop_DMA(&hadc1);
        HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_value, 4);
    }
}

/* ADC conversion is processed later in the main loop. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc == &hadc1)
    {
        flag_adc = 1;
    }
}

static void USART1_StartReceive(void)
{
    (void)HAL_UART_Receive_IT(&huart1, &uart1_rx_byte, 1);
}

/* UART errors such as ORE stop reception on STM32F1; clear and restart here. */
static void USART1_RestartAfterError(void)
{
    HAL_UART_AbortReceive(&huart1);

    __HAL_UART_CLEAR_PEFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_IDLEFLAG(&huart1);

    huart1.ErrorCode = HAL_UART_ERROR_NONE;
    protocol_rx_reset(&uart1_rx_ctx);
    USART1_StartReceive();
}

#if USART1_TX_TEST_MODE
static void usart1_tx_test_send_text(const char *text)
{
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)text, (uint16_t)strlen(text), 200);
}

static void usart1_tx_test_process(void)
{
    uint32_t now = HAL_GetTick();
    char msg[96];

    if ((uint32_t)(now - usart1_tx_test_tick) < USART1_TX_TEST_PERIOD_MS)
    {
        return;
    }

    usart1_tx_test_tick = now;
    usart1_tx_test_count++;

    int len = snprintf(msg, sizeof(msg),
                       "CarSet_Large USART1 TX test, count=%lu, tick=%lu\r\n",
                       (unsigned long)usart1_tx_test_count,
                       (unsigned long)now);

    if (len > 0)
    {
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)len, 200);
    }
}
#endif

/* Keep the UART ISR short: parse one byte, restart one-byte reception. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{

    if (huart == &huart1)
    {
        protocol_rx_push(&uart1_rx_ctx, uart1_rx_byte);
        USART1_StartReceive();
    }
}

/* Pack a measured value as signed fixed-point x10, big-endian. */
static void pack_be_i16(uint8_t* buf, float value)
{
    float scaled = value * 10.0f;
    int16_t v = (scaled >= 0.0f) ? (int16_t)(scaled + 0.5f) : (int16_t)(scaled - 0.5f);

    buf[0] = (uint8_t)(v >> 8);
    buf[1] = (uint8_t)(v & 0xFF);
}

/*
 * STATUS payload:
 *   [0]    switch id
 *   [1]    output state
 *   [2:3] current * 10
 *   [4:5] temperature * 10
 *   [6:7] VIN * 10
 *   [8:9] VOUT * 10
 */
static void build_status_payload(uint8_t* payload)
{
    power_output_state = (HAL_GPIO_ReadPin(POWER_OUTPUT_GPIO_Port, POWER_OUTPUT_Pin) == GPIO_PIN_SET) ? 1U : 0U;
    payload[0] = SWITCH_ID;
    payload[1] = power_output_state;
    pack_be_i16(&payload[2], adc_true[0]);
    pack_be_i16(&payload[4], adc_true[1]);
    pack_be_i16(&payload[6], adc_true[2]);
    pack_be_i16(&payload[8], adc_true[3]);
}

/* Reply to the handset with POWER_OUTPUT_Pin state and the latest ADC values. */
static uint8_t send_status_frame(void)
{
    uint8_t payload[10];
    uint8_t frame_len;

    if (uart1_tx_busy || huart1.gState != HAL_UART_STATE_READY)
    {
        status_tx_pending = 1;
        return 0;
    }

    build_status_payload(payload);
    frame_len = protocol_build_frame(FRAME_TYPE_STATUS, payload, sizeof(payload), tx_buf);
    if (frame_len == 0U) return 0;

    uart1_tx_busy = 1;
    status_tx_pending = 0;
    if (HAL_UART_Transmit_DMA(&huart1, tx_buf, frame_len) != HAL_OK)
    {
        uart1_tx_busy = 0;
        status_tx_pending = 1;
        return 0;
    }

    return 1;
}

/* Convert raw ADC samples to physical values used by the STATUS payload. */
void Prossce_adc()
{
    for (int i = 0; i < 4; i++)
    {
        adc_averages[i] = (float)adc_value[i] / 4095.0f * 3.33f;
    }

    adc_true[0] = adc_averages[1] / 0.09f * 8.0f; /* Current, A */
    adc_true[1] = (adc_averages[0] * 1000.0f + 200.0f) / 12.1f; /* Temperature */
    adc_true[2] = adc_averages[2] * 11.0f; /* VIN, V */
    adc_true[3] = adc_averages[3] * 11.0f; /* VOUT, V */
}

/*
 * Process one validated command frame:
 * - POWER_SET changes POWER_OUTPUT_Pin first, then reports STATUS.
 * - STATUS_REQ only reports STATUS.
 * The car side stays silent unless the handset asks, reducing half-duplex
 * wireless collisions.
 */
static void USART1_TX_TEST_UNUSED Prossce_rx(void)
{
    uint8_t type;
    uint8_t len;
    uint8_t payload[FRAME_MAX_PAYLOAD];

    __disable_irq();
    if (!command_frame_ready)
    {
        __enable_irq();
        return;
    }
    type = command_frame_type;
    len = command_frame_len;
    if (len > 0U) memcpy(payload, command_frame_payload, len);
    command_frame_ready = 0;
    __enable_irq();

    if (type == FRAME_TYPE_POWER_SET && len == 2U && payload[0] == SWITCH_ID)
    {
        uint8_t target_state = payload[1] ? 1U : 0U;

        power_output_state = target_state;

        HAL_GPIO_WritePin(POWER_OUTPUT_GPIO_Port, POWER_OUTPUT_Pin, power_output_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_Delay(50);
        send_status_frame();
    }
    else if (type == FRAME_TYPE_STATUS_REQ && len == 1U && payload[0] == SWITCH_ID)
    {
        HAL_Delay(50);
        send_status_frame();
    }
}

/* USART1 TX-complete belongs to STATUS-frame DMA sending. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart1)
    {
        uart1_tx_busy = 0;
    }
}

/* Abort broken TX/RX state and restart command reception. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart1)
    {
        HAL_UART_AbortTransmit(&huart1);
        uart1_tx_busy = 0;
        USART1_RestartAfterError();
    }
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
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
#if USART1_TX_TEST_MODE
    HAL_GPIO_WritePin(POWER_OUTPUT_GPIO_Port, POWER_OUTPUT_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    usart1_tx_test_tick = HAL_GetTick();
    usart1_tx_test_send_text("\r\nCarSet_Large USART1 TX test start\r\n");
#else
    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_TIM_Base_Start_IT(&htim3);
    protocol_rx_reset(&uart1_rx_ctx);
    USART1_StartReceive();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    //HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

    //HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
#if USART1_TX_TEST_MODE
        usart1_tx_test_process();
#else
        Prossce_rx();

        if (flag_adc == 1)
        {
            Prossce_adc();
            flag_adc = 0;
        }

        if (status_tx_pending && !uart1_tx_busy)
        {
            send_status_frame();
        }
#endif
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
