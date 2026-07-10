/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Car-side remote switch with INA228 + ADC VIN/VOUT
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <string.h>
#include "protocol_crc.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ========================= Wireless protocol ========================= */

#define FRAME_SOF1                 0xA5U
#define FRAME_SOF2                 0x5AU

#define SWITCH_ID                  3U 					// 	THE ONLY THING THAT NEEDS EDITING <-------------------------------------------------- LOOK HERE

#define FRAME_TYPE_POWER_SET       0x01U
#define FRAME_TYPE_STATUS_REQ      0x02U
#define FRAME_TYPE_STATUS          0x81U

#define FRAME_MAX_PAYLOAD          16U
#define FRAME_MAX_SIZE             (2U + 2U + FRAME_MAX_PAYLOAD + 2U)

/* ========================= GPIO mapping ========================= */

#ifndef EN_Pin
#define EN_Pin                     GPIO_PIN_15
#define EN_GPIO_Port               GPIOA
#endif

#ifndef M0_Pin
#define M0_Pin                     GPIO_PIN_15
#define M0_GPIO_Port               GPIOC
#endif

#ifndef M1_Pin
#define M1_Pin                     GPIO_PIN_14
#define M1_GPIO_Port               GPIOC
#endif

#define POWER_OUTPUT_Pin           EN_Pin
#define POWER_OUTPUT_GPIO_Port     EN_GPIO_Port

/* ========================= ADC mapping ========================= */

#define ADC_CHANNEL_COUNT          2U
#define ADC_REF_VOLTAGE            3.33f
#define ADC_MAX_VALUE              4095.0f

#define VIN_DIVIDER_GAIN           11.0f
#define VOUT_DIVIDER_GAIN          11.0f

/* ========================= INA228 mapping ========================= */

#define INA228_ADDR_7BIT           0x40U
#define INA228_ADDR_HAL            (INA228_ADDR_7BIT << 1)

#define INA228_REG_CONFIG          0x00U
#define INA228_REG_ADC_CONFIG      0x01U
#define INA228_REG_SHUNT_CAL       0x02U
#define INA228_REG_VSHUNT          0x04U
#define INA228_REG_VBUS            0x05U
#define INA228_REG_DIETEMP         0x06U
#define INA228_REG_CURRENT         0x07U

#define INA228_CONFIG_RST          0x8000U
#define INA228_CONFIG_DEFAULT      0x0000U

#define INA228_ADC_CONFIG_VALUE    0xFB68U

/*
 * 采样电阻，按你的硬件实际改。
 * 10mΩ = 0.010f
 */
#define INA228_RSHUNT_OHMS         0.010f

/*
 * CURRENT_LSB 由你自己设定。
 * 例如 0.1mA/LSB = 0.0001A/LSB。
 * 电流量程大时要调大，否则 CURRENT 寄存器可能溢出。
 */
#define INA228_CURRENT_LSB_A       0.0001f

/*
 * SHUNT_CAL = 13107.2e6 * CURRENT_LSB * RSHUNT
 * ADCRANGE = 0 时使用这个公式。
 */
#define INA228_SHUNT_CAL_VALUE     ((uint16_t)(13107.2e6f * INA228_CURRENT_LSB_A * INA228_RSHUNT_OHMS + 0.5f))

/*
 * DIETEMP LSB = 7.8125m°C = 0.0078125°C
 */
#define INA228_TEMP_LSB_C          0.0078125f

#define INA228_I2C_TIMEOUT_MS      20U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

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

volatile uint16_t adc_value[ADC_CHANNEL_COUNT];

float adc_voltage[ADC_CHANNEL_COUNT];
float adc_vin = 0.0f;
float adc_vout = 0.0f;

float ina228_current = 0.0f;
float ina228_temperature = 0.0f;

volatile uint8_t flag_adc = 0;

volatile uint8_t command_frame_ready = 0;
volatile uint8_t uart1_tx_busy = 0;
volatile uint8_t status_tx_pending = 0;

uint8_t power_output_state = 0;

uint8_t uart1_rx_byte = 0;

uint8_t command_frame_type = 0;
uint8_t command_frame_len = 0;
uint8_t command_frame_payload[FRAME_MAX_PAYLOAD];

uint8_t tx_buf[FRAME_MAX_SIZE];

FrameRxContext_t uart1_rx_ctx = {0};

uint8_t ina228_ok = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void protocol_rx_reset(FrameRxContext_t* ctx);
static uint8_t protocol_build_frame(uint8_t type, const uint8_t* payload, uint8_t len, uint8_t* out);
static void car_handle_frame(uint8_t type, const uint8_t* payload, uint8_t len);
static void protocol_rx_push(FrameRxContext_t* ctx, uint8_t byte);

static void USART1_StartReceive(void);
static void USART1_RestartAfterError(void);

static void Prossce_adc(void);
static void Prossce_rx(void);

static void pack_be_i16(uint8_t* buf, float value);
static void build_status_payload(uint8_t* payload);
static uint8_t send_status_frame(void);

static HAL_StatusTypeDef INA228_WriteReg16(uint8_t reg, uint16_t value);
static HAL_StatusTypeDef INA228_ReadReg16(uint8_t reg, uint16_t* value);
static HAL_StatusTypeDef INA228_ReadReg24(uint8_t reg, uint32_t* value);

static int32_t sign_extend_20bit(uint32_t value20);
static int32_t sign_extend_24bit(uint32_t value24);

static uint8_t INA228_Init(void);
static uint8_t INA228_ReadCurrentAndTemp(float* current_a, float* temp_c);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ========================= INA228 low-level driver ========================= */

static HAL_StatusTypeDef INA228_WriteReg16(uint8_t reg, uint16_t value)
{
    uint8_t data[2];

    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)(value & 0xFFU);

    return HAL_I2C_Mem_Write(
        &hi2c1,
        INA228_ADDR_HAL,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        2,
        INA228_I2C_TIMEOUT_MS
    );
}

static HAL_StatusTypeDef INA228_ReadReg16(uint8_t reg, uint16_t* value)
{
    uint8_t data[2];
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Mem_Read(
        &hi2c1,
        INA228_ADDR_HAL,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        2,
        INA228_I2C_TIMEOUT_MS
    );

    if (ret == HAL_OK)
    {
        *value = ((uint16_t)data[0] << 8) | data[1];
    }

    return ret;
}

static HAL_StatusTypeDef INA228_ReadReg24(uint8_t reg, uint32_t* value)
{
    uint8_t data[3];
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Mem_Read(
        &hi2c1,
        INA228_ADDR_HAL,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        3,
        INA228_I2C_TIMEOUT_MS
    );

    if (ret == HAL_OK)
    {
        *value = ((uint32_t)data[0] << 16) |
                 ((uint32_t)data[1] << 8)  |
                 ((uint32_t)data[2]);
    }

    return ret;
}

static int32_t sign_extend_20bit(uint32_t value20)
{
    value20 &= 0x000FFFFFU;

    if (value20 & 0x00080000U)
    {
        value20 |= 0xFFF00000U;
    }

    return (int32_t)value20;
}

static int32_t sign_extend_24bit(uint32_t value24)
{
    value24 &= 0x00FFFFFFU;

    if (value24 & 0x00800000U)
    {
        value24 |= 0xFF000000U;
    }

    return (int32_t)value24;
}

static uint8_t INA228_Init(void)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_IsDeviceReady(
        &hi2c1,
        INA228_ADDR_HAL,
        3,
        100
    );

    if (ret != HAL_OK)
    {
        return 0;
    }

    /*
     * 软复位。
     */
    ret = INA228_WriteReg16(INA228_REG_CONFIG, INA228_CONFIG_RST);
    if (ret != HAL_OK)
    {
        return 0;
    }

    HAL_Delay(5);

    /*
     * CONFIG = 0x0000
     * ADCRANGE = 0，对应 ±163.84mV。
     */
    ret = INA228_WriteReg16(INA228_REG_CONFIG, INA228_CONFIG_DEFAULT);
    if (ret != HAL_OK)
    {
        return 0;
    }

    /*
     * 写 SHUNT_CAL。
     * 必须先写这个，CURRENT 寄存器才有意义。
     */
    ret = INA228_WriteReg16(INA228_REG_SHUNT_CAL, INA228_SHUNT_CAL_VALUE);
    if (ret != HAL_OK)
    {
        return 0;
    }

    /*
     * 写 ADC_CONFIG。
     * 注意：0x4527 是写 0x01，不是写 0x00。
     */
    ret = INA228_WriteReg16(INA228_REG_ADC_CONFIG, INA228_ADC_CONFIG_VALUE);
    if (ret != HAL_OK)
    {
        return 0;
    }

    HAL_Delay(20);

    return 1;
}

static uint8_t INA228_ReadCurrentAndTemp(float* current_a, float* temp_c)
{
    uint32_t current_reg24;
    uint16_t temp_reg16;

    int32_t current_raw;
    int16_t temp_raw;

    if (INA228_ReadReg24(INA228_REG_CURRENT, &current_reg24) != HAL_OK)
    {
        return 0;
    }

    if (INA228_ReadReg16(INA228_REG_DIETEMP, &temp_reg16) != HAL_OK)
    {
        return 0;
    }

    /*
     * CURRENT 是 24-bit signed。
     * 电流 = raw * CURRENT_LSB。
     */
    current_raw = sign_extend_20bit((current_reg24 >> 4) & 0x000FFFFFU);
    *current_a = (float)current_raw * INA228_CURRENT_LSB_A;

    /*
     * DIETEMP 是 16-bit signed。
     * 温度 = raw * 0.0078125°C。
     */
    temp_raw = (int16_t)temp_reg16;
    *temp_c = (float)temp_raw * INA228_TEMP_LSB_C;

    return 1;
}

/* ========================= Wireless protocol ========================= */

static void protocol_rx_reset(FrameRxContext_t* ctx)
{
    ctx->state = FRAME_RX_WAIT_SOF1;
    ctx->type = 0;
    ctx->len = 0;
    ctx->index = 0;
    ctx->crc_hi = 0;
}

static uint8_t protocol_build_frame(uint8_t type, const uint8_t* payload, uint8_t len, uint8_t* out)
{
    uint16_t crc;

    if (len > FRAME_MAX_PAYLOAD)
    {
        return 0;
    }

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

static void car_handle_frame(uint8_t type, const uint8_t* payload, uint8_t len)
{
    if ((type == FRAME_TYPE_POWER_SET && len == 2U && payload[0] == SWITCH_ID) ||
        (type == FRAME_TYPE_STATUS_REQ && len == 1U && payload[0] == SWITCH_ID))
    {
        command_frame_type = type;
        command_frame_len = len;

        if (len > 0U)
        {
            memcpy(command_frame_payload, payload, len);
        }

        command_frame_ready = 1;
    }
}

static void protocol_rx_push(FrameRxContext_t* ctx, uint8_t byte)
{
    uint8_t crc_buf[2U + FRAME_MAX_PAYLOAD];
    uint16_t rx_crc;
    uint16_t calc_crc;

    switch (ctx->state)
    {
    case FRAME_RX_WAIT_SOF1:
        if (byte == FRAME_SOF1)
        {
            ctx->state = FRAME_RX_WAIT_SOF2;
        }
        break;

    case FRAME_RX_WAIT_SOF2:
        if (byte == FRAME_SOF2)
        {
            ctx->state = FRAME_RX_TYPE;
        }
        else
        {
            protocol_rx_reset(ctx);

            if (byte == FRAME_SOF1)
            {
                ctx->state = FRAME_RX_WAIT_SOF2;
            }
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

        if (ctx->index >= ctx->len)
        {
            ctx->state = FRAME_RX_CRC_H;
        }
        break;

    case FRAME_RX_CRC_H:
        ctx->crc_hi = byte;
        ctx->state = FRAME_RX_CRC_L;
        break;

    case FRAME_RX_CRC_L:
        crc_buf[0] = ctx->type;
        crc_buf[1] = ctx->len;

        if (ctx->len > 0U)
        {
            memcpy(&crc_buf[2], ctx->payload, ctx->len);
        }

        rx_crc = ((uint16_t)ctx->crc_hi << 8) | byte;
        calc_crc = Protocol_CRC16(crc_buf, (uint8_t)(ctx->len + 2U));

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

/* ========================= UART receive / error recovery ========================= */

static void USART1_StartReceive(void)
{
    (void)HAL_UART_Receive_IT(&huart1, &uart1_rx_byte, 1);
}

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

/* ========================= Measurement / status ========================= */

static void pack_be_i16(uint8_t* buf, float value)
{
    float scaled = value * 10.0f;
    int32_t v32;

    if (scaled >= 0.0f)
    {
        v32 = (int32_t)(scaled + 0.5f);
    }
    else
    {
        v32 = (int32_t)(scaled - 0.5f);
    }

    if (v32 > 32767)
    {
        v32 = 32767;
    }
    else if (v32 < -32768)
    {
        v32 = -32768;
    }

    buf[0] = (uint8_t)((uint16_t)((int16_t)v32) >> 8);
    buf[1] = (uint8_t)((uint16_t)((int16_t)v32) & 0xFFU);
}

static void build_status_payload(uint8_t* payload)
{
    power_output_state =
        (HAL_GPIO_ReadPin(POWER_OUTPUT_GPIO_Port, POWER_OUTPUT_Pin) == GPIO_PIN_SET) ? 1U : 0U;

    payload[0] = SWITCH_ID;
    payload[1] = power_output_state;

    pack_be_i16(&payload[2], ina228_current);
    pack_be_i16(&payload[4], ina228_temperature);
    pack_be_i16(&payload[6], adc_vin);
    pack_be_i16(&payload[8], adc_vout);
}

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

    if (frame_len == 0U)
    {
        return 0;
    }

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

static void Prossce_adc(void)
{
    adc_voltage[0] = (float)adc_value[0] / ADC_MAX_VALUE * ADC_REF_VOLTAGE;
    adc_voltage[1] = (float)adc_value[1] / ADC_MAX_VALUE * ADC_REF_VOLTAGE;

    adc_vin = adc_voltage[0] * VIN_DIVIDER_GAIN;
    adc_vout = adc_voltage[1] * VOUT_DIVIDER_GAIN;
}

static void Prossce_rx(void)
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

    if (len > 0U)
    {
        memcpy(payload, command_frame_payload, len);
    }

    command_frame_ready = 0;

    __enable_irq();

    if (type == FRAME_TYPE_POWER_SET && len == 2U && payload[0] == SWITCH_ID)
    {
        uint8_t target_state = payload[1] ? 1U : 0U;

        power_output_state = target_state;

        HAL_GPIO_WritePin(
            POWER_OUTPUT_GPIO_Port,
            POWER_OUTPUT_Pin,
            power_output_state ? GPIO_PIN_SET : GPIO_PIN_RESET
        );

        HAL_Delay(50);

        send_status_frame();
    }
    else if (type == FRAME_TYPE_STATUS_REQ && len == 1U && payload[0] == SWITCH_ID)
    {
        HAL_Delay(50);

        send_status_frame();
    }
}

/* ========================= HAL callbacks ========================= */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    if (htim->Instance == TIM3)
    {
        HAL_ADC_Stop_DMA(&hadc1);
        HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_value, ADC_CHANNEL_COUNT);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc == &hadc1)
    {
        flag_adc = 1;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart1)
    {
        protocol_rx_push(&uart1_rx_ctx, uart1_rx_byte);
        USART1_StartReceive();
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart1)
    {
        uart1_tx_busy = 0;
    }
}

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
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

    HAL_GPIO_WritePin(M0_GPIO_Port, M0_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M1_GPIO_Port, M1_Pin, GPIO_PIN_RESET);

    HAL_GPIO_WritePin(EN_GPIO_Port, EN_Pin, GPIO_PIN_RESET);
    power_output_state = 0;

    HAL_ADCEx_Calibration_Start(&hadc1);

    ina228_ok = INA228_Init();

    protocol_rx_reset(&uart1_rx_ctx);
    USART1_StartReceive();

    HAL_TIM_Base_Start_IT(&htim3);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

    while (1)
    {
        Prossce_rx();

        if (flag_adc == 1)
        {
            flag_adc = 0;

            Prossce_adc();

            if (ina228_ok)
            {
                if (!INA228_ReadCurrentAndTemp(&ina228_current, &ina228_temperature))
                {
                    ina228_ok = 0;
                    ina228_current = 0.0f;
                    ina228_temperature = 0.0f;
                }
            }
            else
            {
                ina228_ok = INA228_Init();
            }
        }

        if (status_tx_pending && !uart1_tx_busy)
        {
            send_status_frame();
        }
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
    (void)file;
    (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
