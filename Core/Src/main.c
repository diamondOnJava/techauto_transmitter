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
#include "sx1278.h"
#include "ikp.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_BUFFER_MAX_LENGTH 255 // Максимальная длина пакета LoRa (FIFO SX1278)
// Строка данных одного узла: N/D/V/P/E (до 26 символов) + данные ИКП + \r\n
#define NODE_DATA_MAX_LENGTH (26 + IKP_SERIALIZED_MAX_LEN + 2)
#define TIME_BUFFER_LENGTH 2
#define LED_Pin GPIO_PIN_5
#define LED_GPIO_Port GPIOA
#define RECEIVER_RANK 11U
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

#define DEBUG_ENABLED 1     // Отключаем отладочные сообщения для экономии места
#define DX_LR32_UART_TEST 0 // 1: тест DX-LR32; 0: штатная прошивка
#if DEBUG_ENABLED
#define DEBUG_MSG(msg)                                              \
  do                                                                \
  {                                                                 \
    HAL_UART_Transmit(&huart2, (uint8_t *)(msg), strlen(msg), 100); \
  } while (0)
#define DEBUG_PRINTF(fmt, ...)                                    \
  do                                                              \
  {                                                               \
    char buf[96];                                                 \
    snprintf(buf, sizeof(buf), fmt, ##__VA_ARGS__);               \
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, strlen(buf), 100); \
  } while (0)
#else
#define DEBUG_MSG(msg)
#define DEBUG_PRINTF(fmt, ...)
#endif
// Правильный расчёт для 10 секунд с DIV16:
// period = (timeout_ms * 32768) / (1000 * 16) = (10000 * 32768) / 16000 ≈ 20480
#define RTC_WAKEUP_PERIOD_10S 20480

// Протокол сообщений
#define MSG_TYPE_DATA 1U
#define MSG_TYPE_SYNC 5U
#define MSG_HEADER_SIZE 3 // type, network_id, rank

// RS-485 к устройству сопряжения ИКП: USART1 PB6 (TX) / PB7 (RX), DE/~RE трансивера на PB5
#define RS485_TX_Pin GPIO_PIN_6
#define RS485_RX_Pin GPIO_PIN_7
#define RS485_UART_GPIO_Port GPIOB
#define RS485_DE_Pin GPIO_PIN_5
#define RS485_DE_GPIO_Port GPIOB
#define IKP_BAUDRATE 9600U // заводская скорость, п. 6.3.1
#define IKP_ADDRESS 255U   // заводской адрес, после конфигурирования 1..247

// Эмуляция текущего времени для тестов: часы стартуют с этого момента и идут по RTC
#define TEST_CLOCK_YEAR 2026U
#define TEST_CLOCK_MONTH 10U
#define TEST_CLOCK_DAY 16U
#define TEST_CLOCK_HOURS 21U
#define TEST_CLOCK_MINUTES 50U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

RTC_HandleTypeDef hrtc;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim16;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
UART_HandleTypeDef huart1; // RS-485, устройство сопряжения ИКП
IKP_HandleTypeDef ikp;

typedef struct
{
  uint8_t rank;
  uint8_t network_id;
  size_t buffer_size; // Максимальный размер *одной* строки данных в буфере
  char **buffer;      // buffer[i] хранит данные от узла с рангом (i+1)
} Node;

typedef enum
{
  STATE_SLEEP = 0,         // Сон до следующего события (измерения или передачи)
  STATE_MEASUREMENT,       // Выполнение измерения и накопление среднего
  STATE_WAIT_DATA,         // Ожидание данных от предыдущих узлов
  STATE_TRANSMIT,          // Передача данных
  STATE_RECEIVE_TIMEOUT,   // Таймаут приема от предыдущих узлов
  STATE_WAIT_SYNC,         // Ожидание синхронизации времени от приемника
  STATE_WAIT_CONFIGURATION // Ожидание первичной синхронизации времени
} DeviceState;

typedef struct
{
  uint8_t rank;                  // Ранг устройства (нумерация начинается с единицы!!!)
  uint8_t network_id;            // Идентификатор сети
  size_t buffer_size;            // Размер буфера для ОДНОЙ строки данных
  uint16_t wait_timeout_ms;      // Таймаут ожидания от предыдущих узлов (мс на один ранг)
  uint16_t sync_wait_timeout_ms; // Таймаут ожидания сообщения с временем от приемника (мс)
  uint8_t default_alarm_hours;   // Часы будильника по умолчанию
  uint8_t default_alarm_minutes; // Минуты будильника по умолчанию
  uint16_t wakeup_timeout_ms;    // Время пробуждения по таймеру RTC в миллисекундах для STATE_WAIT_CONFIGURATION
  uint16_t wait_conf_timeout_ms; // Время ожидания приема синхронизации времени
} DeviceConfig;

Node *this_transmitter = NULL;
SX1278_HandleTypeDef sx1278;
HAL_StatusTypeDef lora_status;
HAL_StatusTypeDef ads_status;
DeviceConfig device_config;
DeviceState current_state;
size_t packet_size = 0;
volatile int wakeup_flag = 1;
volatile int alarm_flag = 0;          // Флаг для будильника RTC
volatile int lora_interrupt_flag = 0; // Флаг прерывания от DIO0
uint8_t *rx_buffer;
uint8_t rx_buffer_size = 0;

static const uint16_t TD_OPTIONS_US[4] = {200, 400, 800, 1600}; // 0.2/0.4/0.8/1.6 мс

static void TIM16_MicroDelayInit(void)
{
  uint32_t timer_clk = HAL_RCC_GetPCLK1Freq();
  htim16.Init.Prescaler = (timer_clk / 1000000U) - 1U; // 1 тик = 1 мкс
  htim16.Init.Period = 0xFFFF;                         // макс. ~65.5 мс без переполнения
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
    Error_Handler();
}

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
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_RTC_Init(void);
static void MX_TIM16_Init(void);
/* USER CODE BEGIN PFP */
void transmit_data(Node *node);
void check_spi_config(void);
void SystemClock_Config(void);
void enter_to_sleep();
HAL_StatusTypeDef ads1115_init(void);
void RTC_Init(uint16_t timeout_ms);
void Alarm_Init(uint8_t hours, uint8_t minutes);
Node *configure_node(uint8_t rank, uint8_t network_id, size_t buffer_size);
int push_to_packet(Node *transmitter, uint8_t rank, const char *buffer);
void receive_transmit(void);
void sync_time_with_receiver(uint16_t sync_wait_timeout_ms);
uint8_t serialize_data_packet(Node *node, uint8_t *buffer, size_t buffer_len);
int deserialize_data_packet(uint8_t *buffer, size_t buffer_len, Node *node);
void process_sync_packet(uint8_t *buffer, size_t buffer_len);
void sx1278_rx_callback(uint8_t *buffer, uint8_t size);
static void IKP_UART_Init(void);
IKP_CheckResult ikp_poll(const IKP_Date *date);
void wall_clock_set(uint16_t year, uint8_t month, uint8_t day, uint8_t hours, uint8_t minutes);
void wall_clock_get_date(IKP_Date *date);
static void wall_clock_on_rtc_reset(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#if DX_LR32_UART_TEST
#define DX_TEST_INTERVAL_MS 10000U
#define DX_ACK_TIMEOUT_MS 3000U
static uint32_t dx_last_test_tx;
static uint8_t dx_waiting_ack;

// Выводит сообщения теста в консоль USART2.
static void DX_LR32_TestPrint(const char *text)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), 1000);
}

// Учитывает только ответ на текущую посылку узла N1D1.
static void DX_LR32_HandleLine(const char *line)
{
  if (dx_waiting_ack && HAL_GetTick() - dx_last_test_tx < DX_ACK_TIMEOUT_MS &&
      strcmp(line, "ACK,N1D1") == 0)
  {
    dx_waiting_ack = 0U;
    DX_LR32_TestPrint("\r\n[ACK] N1D1\r\n");
    return;
  }

  DX_LR32_TestPrint("\r\n[RX] ");
  DX_LR32_TestPrint(line);
  DX_LR32_TestPrint("\r\n");
}

// Собирает строку без пауз между чтениями и отбрасывает повреждённый кадр целиком.
static void DX_LR32_ServiceRadio(void)
{
  static char line[128];
  static size_t length;
  static uint32_t last_byte_ms;
  static uint8_t discard;
  uint8_t byte;

  // При 9600 8N1 следующий байт приходит через 1,04 мс.
  HAL_StatusTypeDef status = HAL_UART_Receive(&huart1, &byte, 1U, 5U);
  uint32_t now = HAL_GetTick();
  uint32_t errors = huart1.Instance->ISR & (UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE);

  // После потери разделителя следующий пакет должен начаться с чистого буфера.
  if ((length || discard) && (now - last_byte_ms >= 500U))
  {
    if (!discard)
      DX_LR32_TestPrint("\r\n[RX] Incomplete line\r\n");
    length = 0U;
    discard = 0U;
  }

  if (errors || HAL_UART_GetError(&huart1) != HAL_UART_ERROR_NONE ||
      (status != HAL_OK && status != HAL_TIMEOUT))
  {
    __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    if (!discard)
      DX_LR32_TestPrint("\r\n[UART1 RX ERROR] Line discarded\r\n");
    discard = 1U;
    last_byte_ms = now;
    return;
  }
  if (status == HAL_TIMEOUT)
    return;

  last_byte_ms = now;
  if (byte == '\r' || byte == '\n')
  {
    if (length && !discard)
    {
      line[length] = '\0';
      DX_LR32_HandleLine(line);
    }
    length = 0U;
    discard = 0U;
    return;
  }

  if (discard)
    return;

  if (byte < 0x20U || byte > 0x7EU || length >= sizeof(line) - 1U)
  {
    discard = 1U;
    DX_LR32_TestPrint("\r\n[RX] Invalid or oversized line\r\n");
    return;
  }
  line[length++] = (char)byte;
}

// Запускает ожидание ACK только после успешной передачи пакета в модуль.
static void DX_LR32_SendEmulatedPacket(void)
{
  static const char packet[] = "N1D1V0.000P0.000E0I123456G300S42W55C3/9T1Z240517\r\n";
  HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, (uint8_t *)packet, sizeof(packet) - 1U, 1000);
  dx_last_test_tx = HAL_GetTick();
  dx_waiting_ack = (status == HAL_OK);
  if (!dx_waiting_ack)
  {
    DX_LR32_TestPrint("\r\n[UART1 TX ERROR]\r\n");
    return;
  }

  DX_LR32_TestPrint("\r\n[TX] emulated packet: ");
  DX_LR32_TestPrint(packet);
}

// Обслуживает приём, тайм-аут ACK и периодическую отправку.
static void DX_LR32_TestTask(void)
{
  DX_LR32_ServiceRadio();
  uint32_t now = HAL_GetTick();
  if (dx_waiting_ack && (uint32_t)(now - dx_last_test_tx) >= DX_ACK_TIMEOUT_MS)
  {
    dx_waiting_ack = 0U;
    DX_LR32_TestPrint("\r\n[ACK TIMEOUT] No receiver response\r\n");
  }
  if ((uint32_t)(now - dx_last_test_tx) >= DX_TEST_INTERVAL_MS)
  {
    DX_LR32_SendEmulatedPacket();
  }
}

// Настраивает USART1 для DX-LR32 на PB6 (TX) и PB7 (RX).
static void DX_LR32_UART_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  // USART1 PB6/PB7 connects the module. USART2 PA2/PA3 is the terminal.
  gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF0_USART1;
  HAL_GPIO_Init(GPIOB, &gpio);

  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK ||
      HAL_UARTEx_EnableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}
#endif

/*********************  Функции для работы с Node и обработки пакетов *********/
Node *configure_node(uint8_t rank, uint8_t network_id, size_t buffer_size)
{
  Node *transmitter = (Node *)malloc(sizeof(Node));
  if (!transmitter)
  {
    Error_Handler();
  }
  transmitter->rank = rank;
  transmitter->network_id = network_id;
  transmitter->buffer_size = buffer_size;
  // Буфер должен хранить данные от узлов с рангами 1 до rank (включительно)
  // Индекс i соответствует узлу с рангом (i+1)
  transmitter->buffer = (char **)malloc(rank * sizeof(char *));
  if (!transmitter->buffer)
  {
    free(transmitter);
    return NULL;
  }

  for (size_t i = 0; i < rank; i++)
  {
    transmitter->buffer[i] = (char *)malloc(buffer_size + 1);
    if (!transmitter->buffer[i])
    {
      // Освобождаем уже выделенную память
      for (size_t j = 0; j <= i; j++) // Включаем i
      {
        free(transmitter->buffer[j]);
      }
      free(transmitter->buffer);
      free(transmitter);
      return NULL;
    }
    memset(transmitter->buffer[i], 0, buffer_size + 1); // Инициализируем нулями
  }

  char msg[32];
  snprintf(msg, sizeof(msg), "Configured Node: N%d R%d \r\n", transmitter->network_id, transmitter->rank);
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 200);
  return transmitter;
}

int push_to_packet(Node *transmitter, uint8_t rank, const char *buffer)
{
  if (!transmitter || !buffer || rank == 0 || rank > transmitter->rank)
  {
    return -1;
  }
  // Индекс в массиве: rank - 1 (ранг 1 -> индекс 0)
  uint8_t index = rank - 1;
  // Проверяем, пуст ли буфер для этого ранга
  if (strlen(transmitter->buffer[index]) == 0)
  {
    strncpy(transmitter->buffer[index], buffer, transmitter->buffer_size);
    transmitter->buffer[index][transmitter->buffer_size] = '\0'; // Гарантируем null-terminator
    return 0;
  }
  else
  {
    return -1; // Игнорируем, если уже есть данные
  }
}

uint8_t serialize_data_packet(Node *node, uint8_t *buffer, size_t buffer_len)
{
  if (!node || !buffer || buffer_len < 1)
  {
    return 0;
  }
  size_t offset = 0;

  // Заголовок
  buffer[offset++] = MSG_TYPE_DATA;
  if (offset + 1 >= buffer_len)
  {
    return 0;
  }
  buffer[offset++] = node->network_id;
  if (offset + 1 >= buffer_len)
  {
    return 0;
  }
  buffer[offset++] = node->rank;

  // Данные из буфера
  for (uint8_t i = 0; i < node->rank; i++)
  {
    if (!node->buffer || !node->buffer[i] || strlen(node->buffer[i]) == 0)
    {
      continue; // Пропускаем пустые слоты
    }
    size_t len = strlen(node->buffer[i]);
    if (offset + len + 1 >= buffer_len)
    {
      break; // Прерываем, если не хватает места
    }
    memcpy(buffer + offset, node->buffer[i], len + 1); // Копируем вместе с \0
    offset += len + 1;
  }

  // Завершающий \0 (для совместимости, если LoRa ожидает строку)
  if (offset < buffer_len)
  {
    buffer[offset] = '\0';
  }
  else
  {
    offset--; // Если буфер полон, не добавляем \0
  }

  return offset;
}

int deserialize_data_packet(uint8_t *buffer, size_t buffer_len, Node *node)
{
  if (!node || !buffer || buffer_len < MSG_HEADER_SIZE)
    return -1;

  size_t offset = 0;
  uint8_t type = buffer[offset++];
  uint8_t network_id = buffer[offset++];
  uint8_t rank = buffer[offset++];

  if (type != MSG_TYPE_DATA)
  {
    return -1;
  }

  if (network_id != node->network_id || rank >= node->rank)
  {
    char msg[100];
    snprintf(msg, sizeof(msg), "Received DATA from device: Network ID=%d, Rank=%d - packet ignored\r\n", network_id, rank);
    DEBUG_MSG(msg);
    return -1;
  }

  // Восстанавливаем строки
  while (offset < buffer_len && buffer[offset] != '\0')
  {
    size_t len = strlen((char *)(buffer + offset));
    if (len == 0)
      break; // Достигли конца или пустая строка

    // Парсим строку, чтобы определить, от какого ранга она
    char *token_rank_str = strstr((char *)(buffer + offset), "D");
    if (token_rank_str && token_rank_str > (char *)(buffer + offset))
    {
      token_rank_str++; // Пропускаем 'D'
      char *endptr;
      long parsed_rank = strtol(token_rank_str, &endptr, 10);
      if (parsed_rank > 0 && parsed_rank <= node->rank)
      {
        uint8_t target_index = parsed_rank - 1;
        if (strlen(node->buffer[target_index]) == 0)
        { // Только если пусто
          size_t copy_len = len < node->buffer_size ? len : node->buffer_size;
          memcpy(node->buffer[target_index], buffer + offset, copy_len);
          node->buffer[target_index][copy_len] = '\0';
        }
        else
        {
          DEBUG_MSG("Slot already occupied, skipping deserialized data.\r\n");
        }
      }
      else
      {
        DEBUG_PRINTF("Parsed rank %ld is out of bounds for target node rank %d.\r\n", parsed_rank, node->rank);
      }
    }
    else
    {
      DEBUG_MSG("Could not parse rank from received data string.\r\n");
    }

    offset += len + 1; // Переходим к следующей строке (или \0)
  }
  return 0;
}

void process_sync_packet(uint8_t *buffer, size_t buffer_len)
{
  if (buffer_len < 5)
  { // type, network_id, rank, hours, minutes
    return;
  }
  uint8_t type = buffer[0];
  uint8_t network_id = buffer[1];
  uint8_t rank = buffer[2];
  uint8_t hours = buffer[3];
  uint8_t minutes = buffer[4];

  if (type != MSG_TYPE_SYNC || network_id != device_config.network_id || rank != RECEIVER_RANK)
  {
    return;
  }
  Alarm_Init(hours, minutes);
  DEBUG_PRINTF("Sync commad from receiver was parsed! Alarm initialized for %d hours, %d minutes\r\n", hours, minutes);
  lora_status = sx1278_transmit(&sx1278, buffer, buffer_len, 200);
}

void debug_node_contents(Node *node)
{
  if (!node)
    return;
  char msg[50];
  snprintf(msg, sizeof(msg), "\r\n=== Node Debug: ID=%d, Rank=%d ===\r\n", node->network_id, node->rank);
  DEBUG_MSG(msg);
  for (uint8_t i = 0; i < node->rank; i++)
  {
    size_t len = strlen(node->buffer[i]);
    snprintf(msg, sizeof(msg), "Buffer[%d] (len=%zu): ", i, len);
    DEBUG_MSG(msg);
    HAL_UART_Transmit(&huart2, (uint8_t *)node->buffer[i], len, 100);
    HAL_UART_Transmit(&huart2, (uint8_t *)"\r\n", 2, 100);
  }
}

/*************************  Функции для АЦП и отправки данных */

static HAL_StatusTypeDef ads1115_configure(uint16_t mux_bits)
{
  uint16_t config = (0x01 << 15) | (mux_bits << 12) | (0x00 << 9) |
                    (0x01 << 8) | (0x04 << 5) | (0x03 << 0);
  uint8_t config_data[3] = {0x01, config >> 8, config & 0xFF};
  if (HAL_I2C_IsDeviceReady(&hi2c1, ADS_DEVICE_ADDR, 5, 1000) != HAL_OK)
    Error_Handler();
  HAL_Delay(1);
  HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c1, ADS_DEVICE_ADDR, config_data, 3, 1000);
  if (status != HAL_OK)
    Error_Handler();
  return status;
}

// Результат в мВ. Без float: printf/арифметика с плавающей точкой занимали ~25 КБ Flash.
// PGA ±6.144 В: 1 LSB = 6144 / 32768 = 3/16 мВ, округление к ближайшему.
static int32_t ads1115_read_conversion(void)
{
  uint8_t raw[2];
  HAL_Delay(20); // запас по времени преобразования при 128 SPS
  // После записи конфигурации указатель ADS1115 остаётся на регистре 0x01.
  // Перед чтением результата явно выбираем регистр преобразования (0x00).
  uint8_t conversion_register = 0x00;
  if (HAL_I2C_Master_Transmit(&hi2c1, ADS_DEVICE_ADDR, &conversion_register, 1, 500) != HAL_OK)
    Error_Handler();
  if (HAL_I2C_Master_Receive(&hi2c1, ADS_DEVICE_ADDR, raw, 2, 500) != HAL_OK)
    Error_Handler();
  int32_t raw_value = (int16_t)((raw[0] << 8) | raw[1]);
  int32_t scaled = raw_value * 3;
  return scaled >= 0 ? (scaled + 8) / 16 : -((-scaled + 8) / 16);
}

// -712 -> "-0.712" (формат, который ожидает приёмник)
static void format_millivolts(char *buf, size_t len, int32_t mv)
{
  uint32_t a = mv < 0 ? (uint32_t)(-mv) : (uint32_t)mv;
  snprintf(buf, len, "%s%lu.%03lu", mv < 0 ? "-" : "", (unsigned long)(a / 1000), (unsigned long)(a % 1000));
}

int32_t read_polarization_potential(uint16_t td_us)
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

  ads1115_configure(ADS_MUX_AIN2_AIN3);
  int32_t v_pol_mv = ads1115_read_conversion();

  KP_CLOSE(); // возврат в состояние покоя

  DEBUG_PRINTF("Polarization potential = %ld mV (td=%u us)\r\n", (long)v_pol_mv, td_us);
  return v_pol_mv;
}

int32_t read_full_potential(void)
{
  ads1115_configure(ADS_MUX_AIN0_AIN1);
  return ads1115_read_conversion();
}

// Отправка данных

void transmit_data(Node *node)
{
  if (!node)
  {
    Error_Handler();
    return;
  }

  // Опрос устройства сопряжения ИКП на текущую дату
  IKP_Date today;
  wall_clock_get_date(&today);
  IKP_CheckResult ikp_result = ikp_poll(&today);
  char ikp_str[IKP_SERIALIZED_MAX_LEN];
  ikp_serialize(&ikp_result, ikp_str, sizeof(ikp_str));

  // Формируем строку данных текущего узла
  ads1115_init();
  HAL_Delay(50);

  int32_t full_mv = read_full_potential();
  int32_t pol_mv = read_polarization_potential(TD_OPTIONS_US[0]);

  char err_code[3] = "E0";
  if (full_mv < -3500 || full_mv > 3500)
  {
    strcpy(err_code, "E1");
  }
  if (pol_mv < -3500 || pol_mv > 3500)
  {
    strcpy(err_code, "E2");
  }

  char full_str[8], pol_str[8]; // АЦП выдаёт не больше ±6144 мВ: "-6.144"
  format_millivolts(full_str, sizeof(full_str), full_mv);
  format_millivolts(pol_str, sizeof(pol_str), pol_mv);

  // Пример: N1D5V-0.712P-0.698E0I123456G300S42W55C3/9T1Z240517 (до NODE_DATA_MAX_LENGTH символов)
  char packet_str[NODE_DATA_MAX_LENGTH + 1];
  snprintf(packet_str, sizeof(packet_str), "N%dD%dV%sP%s%s%s\r\n",
           node->network_id, node->rank, full_str, pol_str, err_code, ikp_str);

  // Заполняем буфер узла данными от самого себя
  if (push_to_packet(node, node->rank, packet_str) != 0)
  {
    return;
  }

  // Проверяем содержимое узла
  debug_node_contents(node);

  // Создаем и заполняем буфер u8 перед отправкой
  uint8_t serialized_packet[RX_BUFFER_MAX_LENGTH];
  uint8_t ser_size = serialize_data_packet(node, serialized_packet, sizeof(serialized_packet));

  if (ser_size == 0)
  {
    return;
  }

  // Отправляем пакет
  lora_status = sx1278_transmit(&sx1278, serialized_packet, ser_size, 200);
  if (lora_status != HAL_OK)
  {
    Error_Handler();
  }
  else
  {
    DEBUG_MSG("Packet was sent! \r\n");
  }

  // После отправки очищаем буфер
  for (uint8_t i = 0; i < node->rank; i++)
  {
    memset(node->buffer[i], 0, node->buffer_size + 1);
  }
}

void receive_transmit()
{
  /* Если ранг устройства не крайний в подсети, он ретранслятор */
  if (device_config.rank > 1)
  {
    /* Настраиваем таймер для ожидания сообщения от предыдущего устройства */
    uint32_t total_wait_time_ms = (device_config.rank - 1) * device_config.wait_timeout_ms;
    /* Включаем режим приема сообщений у модуля */
    lora_status = sx1278_start_rx_continuous(&sx1278);

    uint32_t current_tick = HAL_GetTick();
    /* Пока не получим сообщение предыдущего и не истечет таймаут */
    while (current_state == STATE_WAIT_DATA)
    {
      if (HAL_GetTick() - current_tick > total_wait_time_ms)
      {
        current_state = STATE_RECEIVE_TIMEOUT;
      }
      if (lora_interrupt_flag)
      {
        lora_interrupt_flag = 0;
        if (rx_buffer_size > 0)
        {
          if (rx_buffer[0] == MSG_TYPE_DATA)
          {
            if (deserialize_data_packet(rx_buffer, rx_buffer_size, this_transmitter) == 0)
            {
              DEBUG_MSG("Received packets: \r\n");
              debug_node_contents(this_transmitter);
              return;
            }
          }
          else if (rx_buffer[0] == MSG_TYPE_SYNC)
          {
            // Если получили SYNC во время ожидания данных, это сигнал завершения цикла
            process_sync_packet(rx_buffer, rx_buffer_size);
            return; // Выходим из функции, состояние изменится в основном цикле
          }
          // Продолжаем ожидание
          lora_status = sx1278_start_rx_continuous(&sx1278);
        }
      }

      HAL_Delay(50);
    }
    /* Таймаут истек */
    if (current_state == STATE_RECEIVE_TIMEOUT)
    {
      DEBUG_MSG("Timeout for receiving previous packets occurred!\r\n");
    }
  }

  current_state = STATE_WAIT_SYNC;
}

HAL_StatusTypeDef ads1115_init()
{
  uint16_t config = (0x01 << 15) | // OS: выполняем конвертацию
                    (0x00 << 12) | // MUX: A0-A1 (дифф режим)
                    (0x00 << 9) |  // PGA: ±6.144V
                    (0x01 << 8) |  // MODE: разовое чтение single-shot
                    (0x04 << 5) |  // DR: data rate (128 SPS)
                    (0x03 << 0);   // COMP_QUE: компаратор встроенный

  uint8_t config_data[3] = {0x01, config >> 8, config & 0xFF};
  HAL_StatusTypeDef isAdsReady = HAL_I2C_IsDeviceReady(&hi2c1, ADS_DEVICE_ADDR, 5, 1000);
  if (isAdsReady != HAL_OK)
  {
    Error_Handler();
  }
  HAL_Delay(20);
  HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c1, ADS_DEVICE_ADDR, config_data, 3, 1000);
  if (status != HAL_OK)
  {
    Error_Handler();
  }
  return isAdsReady;
}

void sync_time_with_receiver(uint16_t sync_wait_timeout_ms)
{
  DEBUG_MSG("Starting SYNC wait\r\n");
  /*TIM16_Init(sync_wait_timeout_ms);
  HAL_TIM_Base_Start_IT(&htim16);*/
  lora_status = sx1278_start_rx_continuous(&sx1278);
  uint32_t curr_tick = HAL_GetTick();
  while (current_state == STATE_WAIT_SYNC) // Используем STATE_WAIT_SYNC
  {
    if (HAL_GetTick() - curr_tick > sync_wait_timeout_ms)
    {
      current_state = STATE_RECEIVE_TIMEOUT;
    }
    if (lora_interrupt_flag)
    {
      lora_interrupt_flag = 0;
      if (rx_buffer_size > 0 && rx_buffer[0] == MSG_TYPE_SYNC)
      {
        process_sync_packet(rx_buffer, rx_buffer_size);
        current_state = STATE_MEASUREMENT;
        return;
      }
    }
    HAL_Delay(50);
  }

  if (current_state == STATE_RECEIVE_TIMEOUT) // Таймер вызвал изменение состояния
  {
    DEBUG_MSG("Timeout occured: default init\r\n");
    Alarm_Init(device_config.default_alarm_hours, device_config.default_alarm_minutes);
    current_state = STATE_MEASUREMENT;
  }
}

void RTC_Init(uint16_t timeout_ms)
{
  HAL_PWR_EnableBkUpAccess();
  // Отключаем WakeUp перед переинициализацией
  HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
  HAL_Delay(10);
  // Очищаем флаги пробуждения
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WUF);
  __HAL_RTC_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);

  // Вычисляем период для WakeUp (период = timeout_ms * 32768 / (1000 * 16))
  // LSI = 32768 / (16 * 1000) = 2.048 Hz -> 488.28125 ms per tick
  // Для 10 секунд -> 10000 / 488.28125 ~= 20.48 -> округляем вверх
  // Итоговая формула uint16_t period = (timeout_ms * 32768) / (1000 * 16);
  uint16_t period = (timeout_ms * 32768) / (1000 * 16);

  if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, period, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK)
  {
    Error_Handler();
  }
}

void RTC_Stop()
{
  if (HAL_RTCEx_DeactivateWakeUpTimer(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_RTC_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);
}

void Alarm_Init(uint8_t hours, uint8_t minutes)
{
  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};
  RTC_AlarmTypeDef sAlarm = {0};

  wall_clock_on_rtc_reset();

  // Устанавливаем текущее время в 00:00:00 (или текущее, если доступно)
  sTime.Hours = 0;
  sTime.Minutes = 0;
  sTime.Seconds = 0;
  sTime.SubSeconds = 0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK)
  {
    Error_Handler();
  }

  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 1;
  sDate.Year = 0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) != HAL_OK)
  {
    Error_Handler();
  }

  // Задаем будильник на следующий день в заданное время
  sAlarm.AlarmTime.Hours = hours;
  sAlarm.AlarmTime.Minutes = minutes;
  sAlarm.AlarmTime.Seconds = 0;
  sAlarm.AlarmTime.SubSeconds = 0;
  sAlarm.AlarmTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sAlarm.AlarmTime.StoreOperation = RTC_STOREOPERATION_RESET;
  sAlarm.AlarmMask = RTC_ALARMMASK_NONE;
  sAlarm.AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL;
  sAlarm.AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_DATE;
  sAlarm.AlarmDateWeekDay = 1; // Используем дату
  sAlarm.Alarm = RTC_ALARM_A;

  // Отключаем предыдущий alarm перед установкой нового
  HAL_RTC_DeactivateAlarm(&hrtc, RTC_ALARM_A);
  alarm_flag = 0;
  HAL_Delay(10);
  if (HAL_RTC_SetAlarm_IT(&hrtc, &sAlarm, RTC_FORMAT_BIN) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_GPIO_DeInit()
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Pin = GPIO_PIN_All & ~(GPIO_PIN_13 | GPIO_PIN_14); // Сохраняем SWD
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = GPIO_PIN_All;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void enter_to_sleep()
{
  // Сохраняем EXTI настройки для DIO0
  uint32_t dio0_exti_line = EXTI->IMR1 & DIO0_Pin; // Сохраняем маску EXTI

  // Отключаем периферию
  //  HAL_SPI_DeInit(&hspi1);
  //  HAL_I2C_DeInit(&hi2c1);
  //  HAL_UART_DeInit(&huart2);
  //
  //  __HAL_RCC_USART2_CLK_DISABLE();
  //  __HAL_RCC_I2C1_CLK_DISABLE();
  //  __HAL_RCC_SPI1_CLK_DISABLE();
  //
  //  __HAL_RCC_PWR_CLK_ENABLE();

  EXTI->IMR1 |= dio0_exti_line; // Восстанавливаем маску EXTI

  HAL_SuspendTick();
  HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);
  HAL_ResumeTick();

  // После пробуждения - полная переинициализация
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_I2C1_Init();
  IKP_UART_Init();

  // Переинициализация LoRa
  sx1278_init(&sx1278);
  sx1278_register_rx_callback(&sx1278, sx1278_rx_callback);
  //  sx1278_start_rx_continuous(&sx1278);
  //  ads1115_init();
}

void check_spi_config(void)
{
  if ((hspi1.Instance->CR1 & SPI_CR1_SPE) == 0)
  {
    MX_SPI1_Init();
  }
}

/* Обработчики прерываний */
void HAL_RTCEx_WakeUpTimerEventCallback(RTC_HandleTypeDef *hrtc)
{
  wakeup_flag = 1;
  // Не изменяем состояние здесь, это делается в основном цикле
}

void HAL_RTC_AlarmAEventCallback(RTC_HandleTypeDef *hrtc)
{
  alarm_flag = 1;
  current_state = STATE_WAIT_DATA; // Готовимся к приему данных
}

void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == DIO0_Pin)
  {
    sx1278_handle_dio0_irq(&sx1278);
    lora_interrupt_flag = 1;
  }
}

void sx1278_rx_callback(uint8_t *buffer, uint8_t size)
{
  static uint8_t rx_buffer_local[RX_BUFFER_MAX_LENGTH];
  if (size <= RX_BUFFER_MAX_LENGTH)
  {
    memcpy(rx_buffer_local, buffer, size);
    rx_buffer = rx_buffer_local;
    rx_buffer_size = size;
  }
}

/*************************  RS-485: устройство сопряжения ИКП (ModBus RTU) */

// USART1 настраивается здесь, а не в CubeMX, поэтому GPIO и тактирование включаются вручную
static void IKP_UART_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitStruct.Pin = RS485_TX_Pin | RS485_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF0_USART1;
  HAL_GPIO_Init(RS485_UART_GPIO_Port, &GPIO_InitStruct);

  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET); // трансивер на приём
  GPIO_InitStruct.Pin = RS485_DE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Alternate = 0;
  HAL_GPIO_Init(RS485_DE_GPIO_Port, &GPIO_InitStruct);

  // RTU: 1 старт-бит, 8 бит данных, без паритета, 1 стоп-бит (п. 6.3.2)
  huart1.Instance = USART1;
  huart1.Init.BaudRate = IKP_BAUDRATE;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

// Расчёт и чтение глубины/скорости коррозии на дату date.
// Результат CCHECK и CCHECKVIR собирается в один объект; при status != IKP_OK данные недостоверны.
IKP_CheckResult ikp_poll(const IKP_Date *date)
{
  IKP_CheckResult res = {0};
  IKP_Status st;

  DEBUG_PRINTF("IKP poll, date %02u.%02u.20%02u\r\n", date->day, date->month, date->year);

  st = ikp_check_wsd(&ikp, date);
  DEBUG_PRINTF("IKP CCHECKWSD: st=%d exc=%d\r\n", st, ikp.last_exception);

  st = ikp_check_virtual_wsd(&ikp, date);
  DEBUG_PRINTF("IKP CCHECKVIRWSD: st=%d exc=%d\r\n", st, ikp.last_exception);

  if (ikp_check(&ikp, date, &res) == IKP_OK)
  {
    ikp_check_virtual(&ikp, date, &res);
  }

  if (res.status == IKP_OK)
  {
    DEBUG_PRINTF("IKP: id=%lu deep=%u um speed=%u vspeed=%u um/y cells=%u/%u\r\n",
                 (unsigned long)res.id, res.depth_um, res.speed_um_year,
                 res.virtual_speed_um_year, res.corroded_cells, res.total_cells);
  }
  else
  {
    DEBUG_PRINTF("IKP poll failed: st=%d exc=%d\r\n", res.status, res.exception);
  }
  return res;
}

/*************************  Часы (эмуляция текущего времени для тестов) */

// RTC используется как относительный таймер: Alarm_Init сбрасывает его в 00:00:00 01.01.2000.
// Поэтому текущее время = точка отсчёта на момент последнего сброса RTC + показания RTC.
static uint32_t wall_clock_base_s = 0; // секунды от 01.01.2000 00:00:00

static uint8_t days_in_month(uint16_t year, uint8_t month)
{
  static const uint8_t days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return (month == 2 && (year % 4) == 0) ? 29 : days[month - 1]; // верно для 2000..2099
}

static uint16_t days_in_year(uint16_t year)
{
  return (year % 4) == 0 ? 366 : 365;
}

// Секунды от 01.01.2000 00:00:00
static uint32_t datetime_to_seconds(uint16_t year, uint8_t month, uint8_t day,
                                    uint8_t hours, uint8_t minutes, uint8_t seconds)
{
  uint32_t days = day - 1;
  for (uint16_t y = 2000; y < year; y++)
    days += days_in_year(y);
  for (uint8_t m = 1; m < month; m++)
    days += days_in_month(year, m);
  return days * 86400UL + hours * 3600UL + minutes * 60UL + seconds;
}

static uint32_t rtc_elapsed_seconds(void)
{
  RTC_TimeTypeDef t;
  RTC_DateTypeDef d;
  HAL_RTC_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
  HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN); // после GetTime: снимает блокировку теневых регистров
  return datetime_to_seconds(2000 + d.Year, d.Month, d.Date, t.Hours, t.Minutes, t.Seconds);
}

void wall_clock_set(uint16_t year, uint8_t month, uint8_t day, uint8_t hours, uint8_t minutes)
{
  wall_clock_base_s = datetime_to_seconds(year, month, day, hours, minutes, 0) - rtc_elapsed_seconds();
}

// Вызывается перед сбросом RTC, чтобы не потерять уже прошедшее время
static void wall_clock_on_rtc_reset(void)
{
  wall_clock_base_s += rtc_elapsed_seconds();
}

void wall_clock_get_date(IKP_Date *date)
{
  uint32_t days = (wall_clock_base_s + rtc_elapsed_seconds()) / 86400UL;
  uint16_t year = 2000;
  while (days >= days_in_year(year))
  {
    days -= days_in_year(year);
    year++;
  }
  uint8_t month = 1;
  while (days >= days_in_month(year, month))
  {
    days -= days_in_month(year, month);
    month++;
  }
  date->year = (uint8_t)(year - 2000);
  date->month = month;
  date->day = (uint8_t)(days + 1);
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
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_RTC_Init();
  MX_TIM16_Init();
  /* USER CODE BEGIN 2 */

  TIM16_MicroDelayInit();
  sx1278.cs_port = NSS_GPIO_Port;
  sx1278.cs_pin = NSS_Pin;
  sx1278.reset_port = RST_GPIO_Port;
  sx1278.reset_pin = RST_Pin;
  sx1278.dio0_port = DIO0_GPIO_Port;
  sx1278.dio0_pin = DIO0_Pin;
  sx1278.hspi = &hspi1;

  IKP_UART_Init();
  ikp.huart = &huart1;
  ikp.de_port = RS485_DE_GPIO_Port;
  ikp.de_pin = RS485_DE_Pin;
  ikp.address = IKP_ADDRESS;
  ikp_init(&ikp);
  // Устройство сопряжения выходит на рабочий режим не более чем за 2 с после подачи питания
  HAL_Delay(2000);

  wall_clock_set(TEST_CLOCK_YEAR, TEST_CLOCK_MONTH, TEST_CLOCK_DAY, TEST_CLOCK_HOURS, TEST_CLOCK_MINUTES);

  ads_status = ads1115_init();
  lora_status = sx1278_init(&sx1278);
  sx1278_register_rx_callback(&sx1278, sx1278_rx_callback);
  if (lora_status != HAL_OK)
  {
    Error_Handler();
  }
  else
  {
    DEBUG_MSG("SX1278 was succesfully initialized!\r\n");
  }

  device_config.rank = 2;                           // Пример: 3
  device_config.network_id = 1;                     // Пример: 1
  device_config.buffer_size = NODE_DATA_MAX_LENGTH; // Размер одной строки данных
  device_config.wait_timeout_ms = 5000;             // 5 sec на ранг
  device_config.sync_wait_timeout_ms = 10000;       // 30 sec
  device_config.default_alarm_hours = 0;
  device_config.default_alarm_minutes = 1;
  device_config.wakeup_timeout_ms = 10000; // 10 sec
  device_config.wait_conf_timeout_ms = 60000;

  this_transmitter = configure_node(device_config.rank, device_config.network_id, device_config.buffer_size);
  if (!this_transmitter)
  {
    Error_Handler();
    while (1)
      ;
  }
  else
  {
    DEBUG_PRINTF("Device's buffer was initialized succesfully! Device configuration: rank = %d, network ID = %d\r\n",
                 device_config.rank, device_config.network_id);
  }
  current_state = STATE_WAIT_CONFIGURATION;
  lora_status = sx1278_start_rx_continuous(&sx1278);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    switch (current_state)
    {
    case STATE_WAIT_CONFIGURATION:
      while (current_state == STATE_WAIT_CONFIGURATION)
      {
        RTC_Init(device_config.wait_conf_timeout_ms);
        enter_to_sleep();

        RTC_Stop();
        if (lora_interrupt_flag)
        {
          lora_interrupt_flag = 0;
          if (rx_buffer && rx_buffer_size > 0 && rx_buffer[0] == MSG_TYPE_SYNC)
          {
            process_sync_packet(rx_buffer, rx_buffer_size);
            current_state = STATE_MEASUREMENT; // Начинаем измерения
            break;
          }
          else
          {
            lora_status = sx1278_start_rx_continuous(&sx1278);
          }
        }
        else if (wakeup_flag)
        {
          Alarm_Init(device_config.default_alarm_hours, device_config.default_alarm_minutes);
          current_state = STATE_MEASUREMENT;
        }
        else
        {
          lora_status = sx1278_start_rx_continuous(&sx1278);
        }
        HAL_Delay(50); // Небольшая задержка для экономии энергии
      }
      break;

    case STATE_MEASUREMENT:
      if (alarm_flag)
      {
        alarm_flag = 0;
        current_state = STATE_WAIT_DATA; // Переходим к приему/передаче
      }
      else
      {
        transmit_data(this_transmitter);
        debug_node_contents(this_transmitter);
        // Ставим блок пробуждения и засыпаем
        RTC_Init(device_config.wakeup_timeout_ms);
        enter_to_sleep();
        RTC_Stop();
      }
      break;

    case STATE_WAIT_DATA:
      HAL_RTC_DeactivateAlarm(&hrtc, RTC_ALARM_A); // Отключаем будильник на время передачи
      HAL_Delay(20);
      RTC_Stop();
      receive_transmit();
      break;

    case STATE_TRANSMIT:
      transmit_data(this_transmitter);
      current_state = STATE_WAIT_CONFIGURATION; // После передачи ждём синхронизацию
      break;

    case STATE_WAIT_SYNC:
      sync_time_with_receiver(device_config.sync_wait_timeout_ms);
      // sync_time_with_receiver устанавливает STATE_MEASUREMENT
      break;

    case STATE_RECEIVE_TIMEOUT:
      // Обрабатывается внутри receive_transmit или sync_time_with_receiver
      current_state = STATE_WAIT_CONFIGURATION; // Продолжаем цикл, ожидая синхронизацию
      break;

    case STATE_SLEEP:
      enter_to_sleep();
      break;

    default:
      current_state = STATE_MEASUREMENT;
    }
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

  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};
  RTC_AlarmTypeDef sAlarm = {0};

  /* USER CODE BEGIN RTC_Init 1 */

  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_RTC;
  PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END RTC_Init 1 */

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

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0;
  sTime.Minutes = 0;
  sTime.Seconds = 0;
  sTime.SubSeconds = 0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 1;
  sDate.Year = 0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the Alarm A
  */
  sAlarm.AlarmTime.Hours = 0;
  sAlarm.AlarmTime.Minutes = 1;
  sAlarm.AlarmTime.Seconds = 0;
  sAlarm.AlarmTime.SubSeconds = 0;
  sAlarm.AlarmTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sAlarm.AlarmTime.StoreOperation = RTC_STOREOPERATION_RESET;
  sAlarm.AlarmMask = RTC_ALARMMASK_NONE;
  sAlarm.AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL;
  sAlarm.AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_DATE;
  sAlarm.AlarmDateWeekDay = 1;
  sAlarm.Alarm = RTC_ALARM_A;
  if (HAL_RTC_SetAlarm_IT(&hrtc, &sAlarm, RTC_FORMAT_BIN) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the WakeUp
  */
  if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, 20428, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */
  /* USER CODE END SPI1_Init 2 */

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
  huart2.Init.BaudRate = 115200;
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

  GPIO_InitStruct.Pin = KP_Pin | KZ_Pin; // если на одном порту; иначе двумя вызовами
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
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, RST_Pin|NSS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : T_NRST_Pin */
  GPIO_InitStruct.Pin = T_NRST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(T_NRST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RST_Pin NSS_Pin */
  GPIO_InitStruct.Pin = RST_Pin|NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : LD3_Pin */
  GPIO_InitStruct.Pin = LD3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DIO0_Pin */
  GPIO_InitStruct.Pin = DIO0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(DIO0_GPIO_Port, &GPIO_InitStruct);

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
  DEBUG_PRINTF("Error was occured");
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
