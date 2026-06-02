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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <clcd.h>
#include <dht.h>
#include <stepper.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

#define ARR_CNT                    5
#define CMD_SIZE                   96

/* DB/product setting */
#define PRODUCT_COUNT              3U
#define PRODUCT_ID_FIRST           1U
#define MAX_STOCK                  10U
#define CIDER_PRODUCT_ID           2U      /* DB에서 사이다 product_id가 다르면 수정 */

/* Refill behavior */
#define REFILL_UNKNOWN_AS_EMPTY    1U      /* 0: SETSTOCK 미수신 시 보충 중단, 1: 0개로 보고 보충 */
#define PRODUCT_PLUS_STEPS         2000U   /* 재고 +1 = 모터 1바퀴. 실제 기구에 맞게 1000/2000/4096 등으로 조정 */
#define PRODUCT_PLUS_DIR           1U      /* 1=CW, 0=CCW */
#define STEPPER_STEP_INTERVAL_MS   1U      /* Stepper_Step(&myMotor, 1) 호출 간격 */

/* Periodic tasks */
#define SENSOR_PERIOD_MS           5000U
#define RTC_POLL_PERIOD_MS         500U
#define BLUE_BTN_ACTIVE_STATE      GPIO_PIN_RESET
#define BLUE_BTN_DEBOUNCE_MS       50U

/* Server command: 현재 iot_server.c의 RESET 분기와 맞춤.
 * 주의: 제공된 서버의 db_reset()은 sales_log도 삭제합니다. 운영용은 RESTOCK 분기 분리를 권장합니다.
 */
#define DB_REFILL_CMD              "[KJM_SQL]RESET\n"

/* RTC를 CubeMX에서 켠 경우 1. RTC가 없으면 0으로 두면 Blue Button 수동 보충만 동작합니다. */
#define USE_RTC_REFILL             1U

/* Bluetooth TX FIFO for no blocking transmit */
#define BT_TX_FIFO_SIZE            256U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c3;

RTC_HandleTypeDef hrtc;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
uint8_t rx2char;
volatile unsigned char rx2Flag = 0;
volatile char rx2Data[CMD_SIZE];

volatile unsigned char btFlag = 0;
uint8_t btchar;
volatile char btData[CMD_SIZE];

Stepper_HandleTypeDef myMotor;
DHT11_TypeDef dht11Data; 

static uint8_t stock[PRODUCT_COUNT] = { MAX_STOCK, MAX_STOCK, MAX_STOCK };
static uint8_t stockKnownMask = 0x00;

static volatile int32_t refillStepLeft = 0;
static uint32_t lastStepperTick = 0;

static volatile uint8_t btTxFifo[BT_TX_FIFO_SIZE];
static volatile uint16_t btTxHead = 0;
static volatile uint16_t btTxTail = 0;
static volatile uint8_t btTxBusy = 0;
static uint8_t btTxByte;

static uint32_t lastAutoRefillDayKey = 0xFFFFFFFFU;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C3_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_RTC_Init(void);
/* USER CODE BEGIN PFP */
void bluetooth_Event(void);
static void BT_SendString(const char *s);
static void BT_TxKick(void);
static void Stock_SetByProductId(int product_id, int remain);
static void RefillAll_Request(const char *reason);
static void Stepper_AddRevolutions(uint16_t rev_count);
static void Stepper_Task(uint32_t now);
static void Button_Task(uint32_t now);
static void DailyRefill_Task(uint32_t now);
static void SensorLcd_Task(uint32_t now, DHT11_TypeDef *dht11Data, char *buff, size_t buffSize);
static void SendStockStatus(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_USART2_UART_Init();
  MX_I2C3_Init();
  MX_USART6_UART_Init();
  MX_RTC_Init();
  /* USER CODE BEGIN 2 */
HAL_UART_Receive_IT(&huart2, &rx2char, 1);
HAL_UART_Receive_IT(&huart6, &btchar, 1);

DHT11_Init();
LCD_init(&hi2c3);
Stepper_Init(&myMotor, GPIOB, GPIO_PIN_12, GPIOB, GPIO_PIN_13,GPIOB, GPIO_PIN_14, GPIOB, GPIO_PIN_15);
Stepper_SetDirection(&myMotor, PRODUCT_PLUS_DIR);
Stepper_SetSpeed(&myMotor, 200, 200);

char buff[30];
LCD_writeStringXY(0, 0, "Stock Manager   ");
printf("start main() stock manager\r\n");
BT_SendString("[KJM_SQL]STM32@BOOT\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
while (1)
{
  const uint32_t now = HAL_GetTick();

  if (rx2Flag)
  {
    printf("recv2 : %s\r\n", (char *)rx2Data);
    rx2Flag = 0;
  }

  if (btFlag)
  {
    btFlag = 0;
    bluetooth_Event();
  }

  Button_Task(now);                    /* Blue Button: all refill */
  DailyRefill_Task(now);               /* RTC 00:00: once per day refill */
  Stepper_Task(now);                   /* one small step at a time, no long delay */
  SensorLcd_Task(now, &dht11Data, buff, sizeof(buff));

  /* No HAL_Delay() here: keep Bluetooth responsive. */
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 10000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, MOTOR_IN1_Pin|MOTOR_IN2_Pin|MOTOR_IN3_Pin|MOTOR_IN4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DHT11_GPIO_Port, DHT11_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : MOTOR_IN1_Pin MOTOR_IN2_Pin MOTOR_IN3_Pin MOTOR_IN4_Pin */
  GPIO_InitStruct.Pin = MOTOR_IN1_Pin|MOTOR_IN2_Pin|MOTOR_IN3_Pin|MOTOR_IN4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : DHT11_Pin */
  GPIO_InitStruct.Pin = DHT11_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DHT11_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void MX_GPIO_LED_ON(int pin)
{
  HAL_GPIO_WritePin(LD2_GPIO_Port, pin, GPIO_PIN_SET);
}

void MX_GPIO_LED_OFF(int pin)
{
  HAL_GPIO_WritePin(LD2_GPIO_Port, pin, GPIO_PIN_RESET);
}

static void BT_SendString(const char *s)
{
  if (s == NULL) return;

  while (*s != '\0')
  {
    uint16_t next = (uint16_t)((btTxHead + 1U) % BT_TX_FIFO_SIZE);
    if (next == btTxTail)
    {
      /* TX buffer full: prevent blocking. Increase BT_TX_FIFO_SIZE if this happens often. */
      break;
    }

    __disable_irq();
    btTxFifo[btTxHead] = (uint8_t)(*s++);
    btTxHead = next;
    __enable_irq();
  }

  BT_TxKick();
}

static void BT_TxKick(void)
{
  __disable_irq();
  if ((btTxBusy == 0U) && (btTxTail != btTxHead))
  {
    btTxByte = btTxFifo[btTxTail];
    btTxTail = (uint16_t)((btTxTail + 1U) % BT_TX_FIFO_SIZE);
    btTxBusy = 1U;
    __enable_irq();
    HAL_UART_Transmit_IT(&huart6, &btTxByte, 1);
    return;
  }
  __enable_irq();
}

static void Stock_SetByProductId(int product_id, int remain)
{
  int idx = product_id - (int)PRODUCT_ID_FIRST;

  if ((idx < 0) || (idx >= (int)PRODUCT_COUNT))
    return;

  if (remain < 0) remain = 0;
  if (remain > (int)MAX_STOCK) remain = (int)MAX_STOCK;

  stock[idx] = (uint8_t)remain;
  stockKnownMask |= (uint8_t)(1U << (uint8_t)idx);

  char lcdBuf[17];
  snprintf(lcdBuf, sizeof(lcdBuf), "P%d Stock:%02d    ", product_id, remain);
  LCD_writeStringXY(0, 0, lcdBuf);
}

static void RefillAll_Request(const char *reason)
{
  char tx[96];

  if (refillStepLeft > 0)
  {
    snprintf(tx, sizeof(tx), "[KJM_SQL]STM32@REFILL_BUSY@%ld\n", (long)refillStepLeft);
    BT_SendString(tx);
    return;
  }

  /*
   * Blue Button은 STM32 내부 RAM 재고값으로 보충 여부를 판단하지 않습니다.
   * 실제 기준은 MariaDB machine_products.stock입니다.
   * 서버가 DB에서 부족 수량을 계산한 뒤 RESTOCK_RUN@localMissing@allMissing을 보내면,
   * STM32는 localMissing 만큼 스텝모터를 회전합니다.
   */
  snprintf(tx, sizeof(tx), "[KJM_SQL]RESTOCK@%s@%d.%d@%d.%d\n",
           reason ? reason : "UNKNOWN",
           dht11Data.temp_byte1, dht11Data.temp_byte2,
           dht11Data.rh_byte1, dht11Data.rh_byte2);
  BT_SendString(tx);

  snprintf(tx, sizeof(tx), "[KJM_SQL]STM32@REFILL_REQ@%s\n", reason ? reason : "UNKNOWN");
  BT_SendString(tx);
  LCD_writeStringXY(0, 0, "REFILL REQUEST  ");
}

static void Stepper_AddRevolutions(uint16_t rev_count)
{
  if (rev_count == 0U) return;

  Stepper_SetDirection(&myMotor, PRODUCT_PLUS_DIR);

  __disable_irq();
  refillStepLeft += (int32_t)rev_count * (int32_t)PRODUCT_PLUS_STEPS;
  __enable_irq();
}

static void Stepper_Task(uint32_t now)
{
  if (refillStepLeft <= 0) return;
  if ((now - lastStepperTick) < STEPPER_STEP_INTERVAL_MS) return;

  lastStepperTick = now;

  /* 기존 stepper 함수 활용: 한 번에 1 step만 진행해서 Bluetooth 지연 방지 */
  Stepper_Step(&myMotor, 1);

  __disable_irq();
  refillStepLeft--;
  int32_t left = refillStepLeft;
  __enable_irq();

  if (left <= 0)
  {
    BT_SendString("[KJM_SQL]STM32@REFILL_DONE\n");
    LCD_writeStringXY(0, 0, "REFILL DONE     ");
  }
}

static void Button_Task(uint32_t now)
{
  static GPIO_PinState lastRaw = GPIO_PIN_SET;
  static GPIO_PinState stable = GPIO_PIN_SET;
  static uint32_t lastChange = 0;

  GPIO_PinState raw = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);

  if (raw != lastRaw)
  {
    lastRaw = raw;
    lastChange = now;
  }

  if ((now - lastChange) >= BLUE_BTN_DEBOUNCE_MS)
  {
    if (raw != stable)
    {
      stable = raw;
      if (stable == BLUE_BTN_ACTIVE_STATE)
        RefillAll_Request("BLUE");
    }
  }
}

static void DailyRefill_Task(uint32_t now)
{
#if USE_RTC_REFILL
  static uint32_t lastPoll = 0;
  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  if ((now - lastPoll) < RTC_POLL_PERIOD_MS)
    return;
  lastPoll = now;

  if (HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK)
    return;

  /* STM32 HAL rule: call GetDate after GetTime to unlock/update RTC shadow registers. */
  if (HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN) != HAL_OK)
    return;

  uint32_t dayKey = ((uint32_t)sDate.Year << 9) |
                    ((uint32_t)sDate.Month << 5) |
                    ((uint32_t)sDate.Date);

  if ((sTime.Hours == 0U) && (sTime.Minutes == 0U) && (sTime.Seconds < 5U))
  {
    if (lastAutoRefillDayKey != dayKey)
    {
      lastAutoRefillDayKey = dayKey;
      RefillAll_Request("AUTO");
    }
  }
#else
  (void)now;
#endif
}

static void SensorLcd_Task(uint32_t now, DHT11_TypeDef *dht11Data, char *buff, size_t buffSize)
{
  static uint32_t lastSensorTick = 0;

  if ((now - lastSensorTick) < SENSOR_PERIOD_MS)
    return;
  lastSensorTick = now;

  *dht11Data = DHT11_readData();
  snprintf(buff, buffSize, "h:%d%% t:%d.%d'C",
           dht11Data->rh_byte1,
           dht11Data->temp_byte1,
           dht11Data->temp_byte2);

  LCD_writeStringXY(1, 0, buff);
  printf("%s\r\n", buff);
}

static void SendStockStatus(void)
{
  char tx[96];

  for (uint8_t i = 0; i < PRODUCT_COUNT; i++)
  {
    uint8_t pid = (uint8_t)(i + PRODUCT_ID_FIRST);
    bool known = ((stockKnownMask & (uint8_t)(1U << i)) != 0U);
    snprintf(tx, sizeof(tx), "[KJM_SQL]STM32@STOCK@%u@%u@%u\n",
             (unsigned)pid, (unsigned)stock[i], known ? 1U : 0U);
    BT_SendString(tx);
  }
}

void bluetooth_Event(void)
{
  char recvBuf[CMD_SIZE] = {0};
  char sendBuf[96] = {0};
  char *payload;
  char *cmd;

  strncpy(recvBuf, (const char *)btData, sizeof(recvBuf) - 1U);
  printf("btData : %s\r\n", recvBuf);

  payload = recvBuf;

  /* Accept both formats:
   *   [KJM_ARD]SETSTOCK@2@9
   *   SETSTOCK@2@9
   */
  if (payload[0] == '[')
  {
    char *right = strchr(payload, ']');
    if (right != NULL)
      payload = right + 1;
  }

  while ((*payload == ' ') || (*payload == '\t')) payload++;

  /* Ignore server notices: "New connected", "Already logged", etc. */
  if ((!strncmp(payload, "New connected", 13)) ||
      (!strncmp(payload, "Already", 7)) ||
      (!strncmp(payload, "Authentication", 14)))
  {
    return;
  }

  cmd = strtok(payload, "@:");
  if (cmd == NULL) return;

  if (!strcmp(cmd, "LED"))
  {
    char *state = strtok(NULL, "@:");
    if (state == NULL) return;

    if (!strcmp(state, "ON"))
      MX_GPIO_LED_ON(LD2_Pin);
    else if (!strcmp(state, "OFF"))
      MX_GPIO_LED_OFF(LD2_Pin);

    snprintf(sendBuf, sizeof(sendBuf), "[KJM_SQL]STM32@LED@%s\n", state);
    BT_SendString(sendBuf);
  }
  else if (!strcmp(cmd, "SETSTOCK") || !strcmp(cmd, "VEND"))
  {
    char *pidStr = strtok(NULL, "@:");
    char *remainStr = strtok(NULL, "@:");
    if ((pidStr == NULL) || (remainStr == NULL)) return;

    int productId = atoi(pidStr);
    int remain = atoi(remainStr);
    Stock_SetByProductId(productId, remain);

    snprintf(sendBuf, sizeof(sendBuf), "[KJM_SQL]STM32@STOCKSET@%d@%d\n", productId, remain);
    BT_SendString(sendBuf);
  }
  else if (!strcmp(cmd, "REFILL"))
  {
    RefillAll_Request("REMOTE");
  }
  else if (!strcmp(cmd, "RESTOCK_RUN"))
  {
    char *localStr = strtok(NULL, "@:");
    char *allStr = strtok(NULL, "@:");
    int localMissing = (localStr != NULL) ? atoi(localStr) : 0;
    int allMissing   = (allStr   != NULL) ? atoi(allStr)   : localMissing;

    if (localMissing < 0) localMissing = 0;
    if (localMissing > 300) localMissing = 300;  /* safety guard */

    for (uint8_t i = 0; i < PRODUCT_COUNT; i++)
      stock[i] = MAX_STOCK;
    stockKnownMask = (uint8_t)((1U << PRODUCT_COUNT) - 1U);

    if (localMissing > 0)
      Stepper_AddRevolutions((uint16_t)localMissing);

    snprintf(sendBuf, sizeof(sendBuf), "[KJM_SQL]STM32@RESTOCK_RUN_OK@LOCAL@%d@ALL@%d\n",
             localMissing, allMissing);
    BT_SendString(sendBuf);

    snprintf(sendBuf, sizeof(sendBuf), "REFILL x%d      ", localMissing);
    LCD_writeStringXY(0, 0, sendBuf);
  }
  else if (!strcmp(cmd, "RESTOCK_OK") || !strcmp(cmd, "RESET_OK"))
  {
    for (uint8_t i = 0; i < PRODUCT_COUNT; i++)
      stock[i] = MAX_STOCK;
    stockKnownMask = (uint8_t)((1U << PRODUCT_COUNT) - 1U);
    BT_SendString("[KJM_SQL]STM32@RESTOCK_OK\n");
  }
  else if (!strcmp(cmd, "RESET"))
  {
    for (uint8_t i = 0; i < PRODUCT_COUNT; i++)
      stock[i] = MAX_STOCK;
    stockKnownMask = (uint8_t)((1U << PRODUCT_COUNT) - 1U);
    BT_SendString("[KJM_SQL]STM32@RESET_OK\n");
  }
  else if (!strcmp(cmd, "GETSTOCK"))
  {
    SendStockStatus();
  }
#if USE_RTC_REFILL
  else if (!strcmp(cmd, "SETTIME"))
  {
    char *hh = strtok(NULL, "@:");
    char *mm = strtok(NULL, "@:");
    char *ss = strtok(NULL, "@:");
    if ((hh != NULL) && (mm != NULL) && (ss != NULL))
    {
      RTC_TimeTypeDef t = {0};
      t.Hours = (uint8_t)atoi(hh);
      t.Minutes = (uint8_t)atoi(mm);
      t.Seconds = (uint8_t)atoi(ss);
      if (HAL_RTC_SetTime(&hrtc, &t, RTC_FORMAT_BIN) == HAL_OK)
        BT_SendString("[KJM_SQL]STM32@SETTIME_OK\n");
    }
  }
#endif
  else
  {
    snprintf(sendBuf, sizeof(sendBuf), "[KJM_SQL]STM32@ERR@UNKNOWN_CMD@%s\n", cmd);
    BT_SendString(sendBuf);
  }
}

PUTCHAR_PROTOTYPE
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 0xFFFF);
  return ch;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    static uint16_t i = 0;

    if ((rx2char == '\r') || (rx2char == '\n'))
    {
      rx2Data[i] = '\0';
      rx2Flag = 1;
      i = 0;
    }
    else
    {
      if (i < (CMD_SIZE - 1U))
        rx2Data[i++] = (char)rx2char;
      else
        i = 0;
    }
    HAL_UART_Receive_IT(&huart2, &rx2char, 1);
  }
  else if (huart->Instance == USART6)
  {
    static uint16_t i = 0;

    if ((btchar == '\n') || (btchar == '\r'))
    {
      btData[i] = '\0';
      btFlag = 1;
      i = 0;
    }
    else
    {
      if (i < (CMD_SIZE - 1U))
        btData[i++] = (char)btchar;
      else
        i = 0;
    }
    HAL_UART_Receive_IT(&huart6, &btchar, 1);
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    __disable_irq();
    btTxBusy = 0U;
    __enable_irq();
    BT_TxKick();
  }
}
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
