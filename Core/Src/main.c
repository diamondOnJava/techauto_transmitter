/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include <string.h>
#include <stdlib.h>
#include "dx_lr32.h"
#include "ikp.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifndef NODE_RANK
#define NODE_RANK 2U
#endif
_Static_assert(NODE_RANK >= 1 && NODE_RANK <= MAX_RANK_IN_SUBNET, "Invalid rank");

#define ADS_DEVICE_ADDR 0x90

#define KP_Pin GPIO_PIN_8
#define KP_GPIO_Port GPIOB
#define KZ_Pin GPIO_PIN_9
#define KZ_GPIO_Port GPIOB

#define ADS_MUX_AIN0_AIN1 0x00 // суммарный потенциал (труба - эл. сравнения)
#define ADS_MUX_AIN2_AIN3 0x03 // поляризационный потенциал (через КП/КЗ)

#define KP_OPEN() HAL_GPIO_WritePin(KP_GPIO_Port, KP_Pin, GPIO_PIN_RESET)
#define KP_CLOSE() HAL_GPIO_WritePin(KP_GPIO_Port, KP_Pin, GPIO_PIN_SET)
#define KZ_OPEN() HAL_GPIO_WritePin(KZ_GPIO_Port, KZ_Pin, GPIO_PIN_RESET)
#define KZ_CLOSE() HAL_GPIO_WritePin(KZ_GPIO_Port, KZ_Pin, GPIO_PIN_SET)

// ИКП подключён к USART2 (PA2/PA3), направление RS-485 задаёт PB5.
#define RS485_DE_Pin GPIO_PIN_5
#define RS485_DE_GPIO_Port GPIOB
#define IKP_BAUDRATE 9600U // заводская скорость, п. 6.3.1
#define IKP_ADDRESS 255U   // заводской адрес, после конфигурирования 1..247

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

RTC_HandleTypeDef hrtc;

TIM_HandleTypeDef htim16;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
IKP_HandleTypeDef ikp;

#define POLARIZATION_DELAY_US 200U

// Настраивает TIM16 на микросекундный шаг.
static void TIM16_MicroDelayInit(void)
{
  uint32_t timer_clk = HAL_RCC_GetPCLK1Freq();
  htim16.Init.Prescaler = (timer_clk / 1000000U) - 1U; // 1 тик = 1 мкс
  htim16.Init.Period = 0xFFFF;                         // макс. ~65.5 мс без переполнения
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
    Error_Handler();
}

// Выдерживает задержку переключения ключей.
static inline void delay_us(uint16_t us)
{
  __HAL_TIM_SET_COUNTER(&htim16, 0);
  HAL_TIM_Base_Start(&htim16);
  while (__HAL_TIM_GET_COUNTER(&htim16) < us)
  {
  }
  HAL_TIM_Base_Stop(&htim16);
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_RTC_Init(void);
static void MX_TIM16_Init(void);


// После ошибки АЦП пропускаем своё измерение, сохраняя ретрансляцию других узлов.
static bool ads1115_read(uint16_t mux_bits, int32_t *mv)
{
  uint16_t config = 0x8183U | (mux_bits << 12); // single-shot, ±6.144 В, 128 SPS
  uint8_t command[] = {0x01, config >> 8, config & 0xFF};
  if (HAL_I2C_IsDeviceReady(&hi2c1, ADS_DEVICE_ADDR, 5, 50) != HAL_OK ||
      HAL_I2C_Master_Transmit(&hi2c1, ADS_DEVICE_ADDR, command, sizeof(command), 50) != HAL_OK)
    return false;

  HAL_Delay(20);
  uint8_t reg = 0x00;
  uint8_t raw[2];
  if (HAL_I2C_Master_Transmit(&hi2c1, ADS_DEVICE_ADDR, &reg, 1, 50) != HAL_OK ||
      HAL_I2C_Master_Receive(&hi2c1, ADS_DEVICE_ADDR, raw, sizeof(raw), 50) != HAL_OK)
    return false;

  // При PGA ±6.144 В один отсчёт равен 3/16 мВ.
  int32_t scaled = (int16_t)((raw[0] << 8) | raw[1]) * 3;
  *mv = scaled >= 0 ? (scaled + 8) / 16 : -((-scaled + 8) / 16);
  return true;
}

// -712 -> "-0.712" (формат, который ожидает приёмник)
static void format_millivolts(char *buf, size_t len, int32_t mv)
{
  uint32_t a = mv < 0 ? (uint32_t)(-mv) : (uint32_t)mv;
  snprintf(buf, len, "%s%lu.%03lu", mv < 0 ? "-" : "", (unsigned long)(a / 1000), (unsigned long)(a % 1000));
}

// Измеряет поляризационный потенциал после переключения ключей.
static bool read_polarization_potential(uint16_t td_us, int32_t *mv)
{
  // Фаза поляризации: КП замкнут, КЗ разомкнут
  KP_CLOSE();
  KZ_OPEN();
  HAL_Delay(50); // время поляризации датчика — подобрать экспериментально

  // Спад импульса поляризации
  KP_OPEN();
  delay_us(td_us); // задержка фронта заряда (0.2-1.6 мс из ряда S1)

  // Перенос заряда на C1
  KZ_CLOSE();
  HAL_Delay(5); // установление RC (R≈10к * C1≈0.1мкФ = 1мс, берём запас)
  KZ_OPEN();    // изолируем C1 перед измерением

  bool ok = ads1115_read(ADS_MUX_AIN2_AIN3, mv);
  KP_CLOSE();
  return ok;
}

// Опрос ИКП с расчётом фактической и виртуальной скорости коррозии.
static IKP_CheckResult ikp_poll(const IKP_Date *date)
{
  IKP_CheckResult result = {0};
  ikp_check_wsd(&ikp, date);
  ikp_check_virtual_wsd(&ikp, date);
  if (ikp_check(&ikp, date, &result) == IKP_OK)
    ikp_check_virtual(&ikp, date, &result);
  return result;
}

// Формирует строку своего узла один раз за цикл опроса.
static void measure(char *line)
{
  RTC_TimeTypeDef time;
  RTC_DateTypeDef date;
  HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
  HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);
  IKP_Date today = {.year = date.Year, .month = date.Month, .day = date.Date};
  IKP_CheckResult result = ikp_poll(&today);
  char fields[IKP_SERIALIZED_MAX_LEN];
  if (!ikp_serialize(&result, fields, sizeof(fields)))
    return;

  int32_t full, pol;
  if (!ads1115_read(ADS_MUX_AIN0_AIN1, &full) ||
      !read_polarization_potential(POLARIZATION_DELAY_US, &pol))
    return;
  unsigned error = (pol < -3500 || pol > 3500) ? 2 : (full < -3500 || full > 3500);
  char a[16], b[16];
  format_millivolts(a, sizeof(a), full);
  format_millivolts(b, sizeof(b), pol);
  int n = snprintf(line, NODE_DATA_MAX_LENGTH + 1, "N%uD%uV%sP%sE%u%s",
                   NETWORK_ID, NODE_RANK, a, b, error, fields);
  if (n < 0 || n > (int)NODE_DATA_MAX_LENGTH)
    line[0] = 0;
}

// Ждёт следующего опроса с запасом на уход частоты RTC приёмника.
static void sleep_until_sync(uint32_t elapsed)
{
  if (elapsed >= 49000U)
    return;
  uint32_t seconds = (50000U - elapsed) / 1000U;
  if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, seconds - 1, RTC_WAKEUPCLOCK_CK_SPRE_16BITS) != HAL_OK)
    return;
  HAL_SuspendTick();
  HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);
  HAL_ResumeTick();
  SystemClock_Config();
  HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
  radio_flush();
}

// SYNC идёт вниз по рангам, измерения — вверх. В каждом окне передаёт один узел.
static void run_cycle(const RadioFrame *sync)
{
  static char rows[NODE_RANK][NODE_DATA_MAX_LENGTH + 1];
  memset(rows, 0, sizeof(rows));
  uint32_t offset = sync->sender == RECEIVER_RANK ? 0U :
                    (MAX_RANK_IN_SUBNET - sync->sender + 1U) * SYNC_STEP_MS;
  uint32_t start = HAL_GetTick() - offset;
  radio_set_clock(&hrtc, sync->stamp, offset / 1000U);
  if (NODE_RANK > 1)
  {
    uint32_t relay_at = (MAX_RANK_IN_SUBNET - NODE_RANK + 1U) * SYNC_STEP_MS;
    uint32_t elapsed = HAL_GetTick() - start;
    if (elapsed < relay_at)
      HAL_Delay(relay_at - elapsed);
    radio_send('S', NODE_RANK, sync->stamp, "");
  }

  measure(rows[NODE_RANK - 1]);
  uint32_t slot = FIRST_DATA_MS + (NODE_RANK - 1U) * DATA_SLOT_MS;
  RadioFrame frame;
  while (HAL_GetTick() - start < slot)
  {
    if (!radio_receive(&frame) || frame.type != 'D' || frame.sender >= NODE_RANK ||
        strcmp(frame.stamp, sync->stamp) != 0)
      continue;
    char *row = rows[frame.origin - 1];
    if (!row[0])
      strcpy(row, frame.data);
  }

  for (unsigned i = 0; i < NODE_RANK; ++i)
  {
    if (!rows[i][0])
      continue;
    if (HAL_GetTick() - start >= slot + DATA_SLOT_MS - 500U)
      break;
    if (!radio_send('D', NODE_RANK, sync->stamp, rows[i]))
      break;
    if (i + 1U < NODE_RANK)
      HAL_Delay(DATA_SLOT_MS / (MAX_RANK_IN_SUBNET + 1U));
  }
  sleep_until_sync(HAL_GetTick() - start);
}

// Запускает измерение только по новой метке от приёмника или старшего ранга.
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_RTC_Init();
  MX_TIM16_Init();
  TIM16_MicroDelayInit();
  DX_LR32_UART_Init();

  ikp.huart = &huart2;
  ikp.de_port = RS485_DE_GPIO_Port;
  ikp.de_pin = RS485_DE_Pin;
  ikp.address = IKP_ADDRESS;
  ikp_init(&ikp);
  HAL_Delay(2000);

  char last[STAMP_LENGTH + 1] = {0};
  RadioFrame sync;
  uint32_t waiting_since = HAL_GetTick();
  while (1)
  {
    // Разрешаем повторную привязку после длительного отсутствия приёмника.
    if (HAL_GetTick() - waiting_since > 90000U)
      last[0] = 0;
    if (radio_receive(&sync) && sync.type == 'S' && sync.sender > NODE_RANK &&
        strcmp(sync.stamp, last) > 0)
    {
      strcpy(last, sync.stamp);
      run_cycle(&sync);
      waiting_since = HAL_GetTick();
    }
  }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV4;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00503D58;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  hrtc.Init.OutPutPullUp = RTC_OUTPUT_PULLUP_NONE;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */

  /* USER CODE END Check_RTC_BKUP */

  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}


/**
  * @brief TIM16 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM16_Init(void)
{

  /* USER CODE BEGIN TIM16_Init 0 */

  /* USER CODE END TIM16_Init 0 */

  /* USER CODE BEGIN TIM16_Init 1 */

  /* USER CODE END TIM16_Init 1 */
  htim16.Instance = TIM16;
  htim16.Init.Prescaler = 0;
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = 65535;
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim16.Init.RepetitionCounter = 0;
  htim16.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM16_Init 2 */

  /* USER CODE END TIM16_Init 2 */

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
  huart2.Init.BaudRate = IKP_BAUDRATE;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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

  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = KP_Pin | KZ_Pin | RS485_DE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(KP_GPIO_Port, &GPIO_InitStruct);
  HAL_GPIO_WritePin(KP_GPIO_Port, KP_Pin, GPIO_PIN_SET);   // КП замкнут (состояние покоя)
  HAL_GPIO_WritePin(KZ_GPIO_Port, KZ_Pin, GPIO_PIN_RESET); // КЗ разомкнут

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();


  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : T_NRST_Pin */
  GPIO_InitStruct.Pin = T_NRST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(T_NRST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD3_Pin */
  GPIO_InitStruct.Pin = LD3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD3_GPIO_Port, &GPIO_InitStruct);


  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
