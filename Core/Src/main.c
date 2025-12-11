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
#include "LoRa.h"
#include "sx1278.h"
/* USER CODE END Includes */
/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_BUFFER_MAX_LENGTH 64 // Уменьшен для экономии FLASH
#define TIME_BUFFER_LENGTH 2
#define LED_Pin GPIO_PIN_5
#define LED_GPIO_Port GPIOA
#define RECEIVER_RANK 127U

#define DEBUG_ENABLED 1 // Отключаем отладочные сообщения для экономии места
#if DEBUG_ENABLED
#define DEBUG_MSG(msg)                                              \
  do                                                                \
  {                                                                 \
    HAL_UART_Transmit(&huart2, (uint8_t *)(msg), strlen(msg), 100); \
  } while (0)
#define DEBUG_PRINTF(fmt, ...)                                    \
  do                                                              \
  {                                                               \
    char buf[128];                                                \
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
#define MSG_HEADER_SIZE 3       // type, network_id, rank
#define MSG_SYNC_PAYLOAD_SIZE 2 // hours, minutes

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
} DeviceConfig;

Node *this_transmitter = NULL;
SX1278_HandleTypeDef sx1278;
DeviceConfig device_config;
DeviceState current_state;
size_t packet_size = 0;
int wakeup_flag = 1;
int alarm_flag = 0;          // Флаг для будильника RTC
int lora_interrupt_flag = 0; // Флаг прерывания от DIO0
uint8_t *rx_buffer;
uint8_t rx_buffer_size = 0;

// Переменные для накопления среднего значения
float accumulated_voltage = 0.0;
int measurement_count = 0;
uint32_t next_measurement_time_ms = 0; // Время следующего измерения в ms (от начала суток)
uint32_t transmission_time_ms = 0;     // Время передачи в ms (от начала суток)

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
float read_voltage_ads1115(void);
void transmit_data(Node *node);
void check_spi_config(void);
void SystemClock_Config(void);
void enter_to_sleep(void);
void ads1115_init(void);
void RTC_Init(uint16_t timeout_ms);
void Alarm_Init(uint8_t hours, uint8_t minutes);
Node *configure_node(uint8_t rank, uint8_t network_id, size_t buffer_size);
int push_to_packet(Node *transmitter, uint8_t rank, const char *buffer);
void receive_transmit(void);
void sync_time_with_receiver(uint16_t sync_wait_timeout_ms);
uint8_t serialize_data_packet(Node *node, uint8_t *buffer, size_t buffer_len);
int deserialize_data_packet(uint8_t *buffer, size_t buffer_len, Node *node);
void process_sync_packet(uint8_t *buffer, size_t buffer_len);
uint32_t time_to_ms(uint8_t hours, uint8_t minutes);
void init_measurement_cycle(void);
void perform_measurement_and_accumulate(void);
/* USER CODE END PFP */
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

uint32_t time_to_ms(uint8_t hours, uint8_t minutes)
{
  return (hours * 3600 + minutes * 60) * 1000UL;
}

void init_measurement_cycle(void)
{
  // Сброс счётчиков для накопления среднего
  accumulated_voltage = 0.0;
  measurement_count = 0;

  RTC_TimeTypeDef sTime = {0};

  // Рассчитываем время следующего измерения (например, каждые 30 минут)
  HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
  uint32_t current_time_ms = time_to_ms(sTime.Hours, sTime.Minutes); // Требует уточнения получения времени из RTC
  uint32_t interval_ms = 30 * 60 * 1000;                             // 30 минут
  next_measurement_time_ms = current_time_ms + interval_ms;

  // Рассчитываем время передачи (например, в 09:30 каждый день)
  transmission_time_ms = time_to_ms(9, 30); // Пример времени передачи

  // Если текущее время уже прошло 9:30, переносим на следующий день
  if (current_time_ms > transmission_time_ms)
  {
    transmission_time_ms += 24 * 3600 * 1000UL; // +24 часа
  }
  DEBUG_PRINTF("Init measurement cycle. Next measurement at ~%lu ms, transmission at %lu ms\r\n", next_measurement_time_ms, transmission_time_ms);
}

void perform_measurement_and_accumulate(void)
{
  if (measurement_count == 0)
  {
    DEBUG_MSG("Starting measurement cycle.\r\n");
  }
  ads1115_init();
  float voltage = read_voltage_ads1115();
  if (voltage != -999.0)
  { // Предполагаем, что -999.0 - ошибка
    accumulated_voltage += voltage;
    measurement_count++;
    DEBUG_PRINTF("Accumulated voltage: %.3f, count: %d\r\n", accumulated_voltage, measurement_count);
  }
}

/*********************  Функции для работы с Node и обработки пакетов *********/
Node *configure_node(uint8_t rank, uint8_t network_id, size_t buffer_size)
{
  Node *transmitter = (Node *)malloc(sizeof(Node));
  if (!transmitter)
  {
    DEBUG_MSG("Error with Node initialization! \r\n");
    return NULL;
  }
  transmitter->rank = rank;
  transmitter->network_id = network_id;
  transmitter->buffer_size = buffer_size;
  // Буфер должен хранить данные от узлов с рангами 1 до rank (включительно)
  // Индекс i соответствует узлу с рангом (i+1)
  transmitter->buffer = (char **)malloc(rank * sizeof(char *));
  if (!transmitter->buffer)
  {
    DEBUG_MSG("Error with Node's buffer initialization! \r\n");
    free(transmitter);
    return NULL;
  }

  for (size_t i = 0; i < rank; i++)
  {
    transmitter->buffer[i] = (char *)malloc(buffer_size + 1);
    if (!transmitter->buffer[i])
    {
      DEBUG_MSG("Error allocating buffer row! \r\n");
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

  char msg[50];
  snprintf(msg, sizeof(msg), "Configured Node: N%d R%d \r\n", transmitter->network_id, transmitter->rank);
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 200);
  return transmitter;
}

int push_to_packet(Node *transmitter, uint8_t rank, const char *buffer)
{
  if (!transmitter || !buffer || rank == 0 || rank > transmitter->rank)
  {
    DEBUG_PRINTF("Error pushing to packet: invalid params. Rank=%d, NodeRank=%d\r\n", rank, transmitter->rank);
    return -1;
  }
  // Индекс в массиве: rank - 1 (ранг 1 -> индекс 0)
  uint8_t index = rank - 1;
  // Проверяем, пуст ли буфер для этого ранга
  if (strlen(transmitter->buffer[index]) == 0)
  {
    strncpy(transmitter->buffer[index], buffer, transmitter->buffer_size);
    transmitter->buffer[index][transmitter->buffer_size] = '\0'; // Гарантируем null-terminator
    DEBUG_PRINTF("Pushed to slot %d (rank %d): %s\r\n", index, rank, buffer);
    return 0;
  }
  else
  {
    DEBUG_PRINTF("Warning: Slot %d (rank %d) already has data, ignoring new data.\r\n", index, rank);
    return -1; // Игнорируем, если уже есть данные
  }
}

uint8_t serialize_data_packet(Node *node, uint8_t *buffer, size_t buffer_len)
{
  if (!node || !buffer || buffer_len < 1)
  {
    DEBUG_MSG("ERROR: Invalid parameters for serialize\r\n");
    return 0;
  }
  size_t offset = 0;

  // Заголовок
  buffer[offset++] = MSG_TYPE_DATA;
  if (offset + 1 >= buffer_len)
  {
    DEBUG_MSG("ERROR: Buffer overflow at network_id\r\n");
    return 0;
  }
  buffer[offset++] = node->network_id;
  if (offset + 1 >= buffer_len)
  {
    DEBUG_MSG("ERROR: Buffer overflow at rank\r\n");
    return 0;
  }
  buffer[offset++] = node->rank;

  // Данные из буфера
  for (uint8_t i = 0; i < node->rank; i++)
  {
    if (!node->buffer || !node->buffer[i] || strlen(node->buffer[i]) == 0)
    {
      DEBUG_PRINTF("Slot %d (rank %d) is empty, skipping.\r\n", i, i + 1);
      continue; // Пропускаем пустые слоты
    }
    size_t len = strlen(node->buffer[i]);
    if (offset + len + 1 >= buffer_len)
    { // +1 для \0
      char overflow[80];
      snprintf(overflow, sizeof(overflow), "WARNING: Not enough space for string %d (need %u, have %u)\r\n", i, (unsigned int)len + 1, (unsigned int)(buffer_len - offset));
      DEBUG_MSG(overflow);
      break; // Прерываем, если не хватает места
    }
    memcpy(buffer + offset, node->buffer[i], len + 1); // Копируем вместе с \0
    offset += len + 1;
    DEBUG_PRINTF("Serialized slot %d (rank %d): '%s' (len=%u), offset now=%u\r\n", i, i + 1, node->buffer[i], (unsigned int)len, (unsigned int)offset);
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

  DEBUG_PRINTF("Serialized DATA packet - %u bytes\r\n", (unsigned int)offset);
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
    DEBUG_PRINTF("Received non-DATA packet (type %d) for deserialization.\r\n", type);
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
          DEBUG_PRINTF("Deserialized to slot %d (rank %d): %s\r\n", target_index, (uint8_t)parsed_rank, node->buffer[target_index]);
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
    DEBUG_MSG("Invalid SYNC packet length.\r\n");
    return;
  }
  uint8_t type = buffer[0];
  uint8_t network_id = buffer[1];
  uint8_t rank = buffer[2];
  uint8_t hours = buffer[3];
  uint8_t minutes = buffer[4];

  if (type != MSG_TYPE_SYNC || network_id != device_config.network_id || rank != RECEIVER_RANK)
  {
    DEBUG_MSG("Invalid SYNC packet header.\r\n");
    return;
  }

  DEBUG_PRINTF("Received SYNC packet: %02d:%02d\r\n", hours, minutes);
  // Устанавливаем будильник на время передачи (например, 9:30)
  Alarm_Init(hours, minutes);
  // Инициализируем цикл измерений
  init_measurement_cycle();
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
float read_voltage_ads1115(void)
{
  uint16_t config[2] = {0};
  int16_t raw_value;
  float voltage;

  HAL_StatusTypeDef isReady = HAL_I2C_IsDeviceReady(&hi2c1, 0x90, 5, 100);
  if (isReady != HAL_OK)
  {
    DEBUG_MSG("ADS not ready! \r\n");
  }

  // Запрос данных от АЦП
  HAL_StatusTypeDef status =
      HAL_I2C_Master_Transmit(&hi2c1, 0x90, (uint8_t[]){0x00}, 1, 100);
  if (status != HAL_OK)
  {
    DEBUG_MSG("Error during sending conv reg to ADS! \r\n");
  }

  status = HAL_I2C_Master_Receive(&hi2c1, 0x90, (uint8_t *)&config, 2, 100);
  if (status != HAL_OK)
  {
    DEBUG_MSG("Error during receiving data from ADS! \r\n");
  }

  // Конвертация
  raw_value = ((config[0] << 8) | config[1]);
  voltage = (raw_value * 6.144) / 32768.0;

  // Выводим в консоль
  char msg[32];
  sprintf(msg, "Read voltage: %.3f \r\n", voltage);
  DEBUG_MSG(msg);

  return voltage;
}

void transmit_data(Node *node)
{
  if (!node)
  {
    DEBUG_MSG("Error: Node is NULL\r\n");
    return;
  }

  // Формируем строку данных текущего узла
  float avg_voltage = (measurement_count > 0) ? (accumulated_voltage / measurement_count) : 0.0;
  char err_code[3] = "E0";
  if (avg_voltage < -3.5 || avg_voltage > 3.5)
  {
    strcpy(err_code, "E1");
  }
  char packet_str[64]; // Размер строки данных
  snprintf(packet_str, sizeof(packet_str), "N%dD%dV%.3f%s\r\n", node->network_id, node->rank, avg_voltage, err_code);

  // Заполняем буфер узла данными от самого себя
  if (push_to_packet(node, node->rank, packet_str) != 0)
  {
    DEBUG_MSG("Error: Failed to push own packet to node\r\n");
    return;
  }

  // Проверяем содержимое узла
  debug_node_contents(node);

  // Создаем и заполняем буфер u8 перед отправкой
  uint8_t serialized_packet[RX_BUFFER_MAX_LENGTH];
  uint8_t ser_size = serialize_data_packet(node, serialized_packet, sizeof(serialized_packet));

  if (ser_size == 0)
  {
    DEBUG_MSG("Serialization failed, not sending.\r\n");
    return;
  }

  // Отправляем пакет
  uint8_t status = sx1278_transmit(&sx1278, serialized_packet, ser_size, 200);
  if (status != 1)
  {
    DEBUG_MSG("LoRa can't send data! \r\n");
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
  DEBUG_MSG("Buffer cleared after transmission.\r\n");
}

void receive_transmit()
{
  /* Если ранг устройства не крайний в подсети, он ретранслятор */
  if (device_config.rank > 1)
  {
    /* Настраиваем таймер для ожидания сообщения от предыдущего устройства */
    uint32_t total_wait_time_ms = (device_config.rank - 1) * device_config.wait_timeout_ms;
    TIM16_Init(total_wait_time_ms);
    HAL_TIM_Base_Start_IT(&htim16);

    /* Включаем режим приема сообщений у модуля */
    sx1278_start_rx_continuous(&sx1278);

    /* Пока не получим сообщение предыдущего и не истечет таймаут */
    while (current_state == STATE_WAIT_DATA)
    {
      if (lora_interrupt_flag)
      {
        lora_interrupt_flag = 0;
        if (rx_buffer_size > 0)
        {
          DEBUG_MSG("Received packet during data wait!\r\n");
          // Проверяем тип пакета
          if (rx_buffer[0] == MSG_TYPE_DATA)
          {
            if (deserialize_data_packet(rx_buffer, rx_buffer_size, this_transmitter) == 0)
            {
              debug_node_contents(this_transmitter);
            }
          }
          else if (rx_buffer[0] == MSG_TYPE_SYNC)
          {
            // Если получили SYNC во время ожидания данных, это сигнал завершения цикла
            DEBUG_MSG("Received SYNC during data wait, cycle ended early.\r\n");
            process_sync_packet(rx_buffer, rx_buffer_size);
            // Очищаем таймер, так как цикл завершён
            HAL_TIM_Base_Stop_IT(&htim16);
            return; // Выходим из функции, состояние изменится в основном цикле
          }
          else
          {
            DEBUG_MSG("Received unknown packet type during data wait.\r\n");
          }
          // Продолжаем ожидание
          sx1278_start_rx_continuous(&sx1278);
        }
      }

      HAL_Delay(50);
    }
    /* Таймаут истек */
    if (current_state == STATE_RECEIVE_TIMEOUT)
    {
      DEBUG_MSG("Timeout for receiving previous packets occurred!\r\n");
      // Даже если таймаут, мы всё равно переходим к передаче (своих данных или накопленных)
    }
    /* Теперь нужно остановить таймер */
    HAL_TIM_Base_Stop_IT(&htim16);
  }
  /* Если ранг = 1, это крайний в подсети передатчик
   * Сразу переходит к передаче (STATE_TRANSMIT будет установлено в основном цикле) */
  else
  {
    DEBUG_MSG("Rank 1, skipping data reception.\r\n");
  }

  current_state = STATE_TRANSMIT; // Передача будет выполнена в основном цикле
}

void ads1115_init()
{
  uint16_t config = (0x01 << 15) | // OS: выполняем конвертацию
                    (0x00 << 12) | // MUX: A0-A1 (дифф режим)
                    (0x00 << 9) |  // PGA: ±6.144V
                    (0x01 << 8) |  // MODE: разовое чтение single-shot
                    (0x04 << 5) |  // DR: data rate (128 SPS)
                    (0x03 << 0);   // COMP_QUE: компаратор встроенный

  uint8_t config_data[3] = {0x01, config >> 8, config & 0xFF};
  HAL_StatusTypeDef isAdsReady = HAL_I2C_IsDeviceReady(&hi2c1, 0x90, 5, 1000);
  if (isAdsReady != HAL_OK)
  {
    DEBUG_MSG("Error during ADS initialization! \r\n");
  }

  HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c1, 0x90, config_data, 3, 1000);
  if (status != HAL_OK)
  {
    DEBUG_MSG("Error during ADS configuration! \r\n");
  }
}

void sync_time_with_receiver(uint16_t sync_wait_timeout_ms)
{
  DEBUG_PRINTF("Starting SYNC wait, timeout: %d ms\r\n", sync_wait_timeout_ms);
  TIM16_Init(sync_wait_timeout_ms);
  HAL_TIM_Base_Start_IT(&htim16);
  sx1278_start_rx_continuous(&sx1278);

  while (current_state == STATE_WAIT_SYNC) // Используем STATE_WAIT_SYNC
  {
    if (lora_interrupt_flag) {
      lora_interrupt_flag = 0;
      if (rx_buffer_size > 0 && rx_buffer[0] == MSG_TYPE_SYNC) {
        DEBUG_MSG("Received SYNC packet for time sync!\r\n");
        process_sync_packet(rx_buffer, rx_buffer_size);
        current_state = STATE_MEASUREMENT;
        HAL_TIM_Base_Stop_IT(&htim16);
        return;
      }
    }
    HAL_Delay(50);
  }

  if (current_state == STATE_RECEIVE_TIMEOUT) // Таймер вызвал изменение состояния
  {
    DEBUG_MSG("Timeout waiting for synchro time! Using default alarm.\r\n");
    Alarm_Init(device_config.default_alarm_hours, device_config.default_alarm_minutes);
    init_measurement_cycle(); // Инициализируем цикл даже без синхронизации
    current_state = STATE_MEASUREMENT;
  }
  HAL_TIM_Base_Stop_IT(&htim16);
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
  // Предполагаем, что LSI = 32768 / (16 * 1000) = 2.048 Hz -> 488.28125 ms per tick
  // Но спецификация говорит 10 секунд -> 10000 / 488.28125 ~= 20.48 -> округляем вверх
  // Используем константу
  // uint16_t period = (timeout_ms * 32768) / (1000 * 16);
  uint16_t period = RTC_WAKEUP_PERIOD_10S; // Используем константу для 10 секунд

  if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, period, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK)
  {
    DEBUG_MSG("RTC WakeUp setup failed\r\n");
  }
  else
  {
    DEBUG_PRINTF("RTC WakeUp set to ~%u ms (period=%u)\r\n", (period * 1000 * 16) / 32768, period);
  }
}

void RTC_Stop()
{
  if (HAL_RTCEx_DeactivateWakeUpTimer(&hrtc) != HAL_OK)
  {
    DEBUG_MSG("RTC deactivate failed\r\n");
  }
  __HAL_RTC_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);
}

void TIM16_Init(uint16_t timeout_ms)
{
  __HAL_TIM_CLEAR_IT(&htim16, TIM_IT_UPDATE);
  // htim16.Instance = TIM16; // Уже инициализирован
  // Используем тактовую частоту APB (предположим 8 МГц / 16000 = 500 Гц, т.е. 2 мс на тик)
  // Чтобы таймер сработал через timeout_ms, нужно period = (timeout_ms / 2) - 1
  // htim16.Init.Prescaler = 16000 - 1; // Установлен в MX_TIM16_Init
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = (timeout_ms / 2) - 1; // Пример для 2ms per tick
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim16.Init.RepetitionCounter = 0;
  htim16.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  // __HAL_RCC_TIM16_CLK_ENABLE(); // Уже включён
  HAL_NVIC_SetPriority(TIM16_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM16_IRQn);
  HAL_TIM_Base_Init(&htim16);
}

void Alarm_Init(uint8_t hours, uint8_t minutes)
{
  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};
  RTC_AlarmTypeDef sAlarm = {0};

  // Устанавливаем текущее время в 00:00:00 (или текущее, если доступно)
  sTime.Hours = hours;
  sTime.Minutes = minutes;
  sTime.Seconds = 0;
  sTime.SubSeconds = 0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK)
  {
    Error_Handler();
  }
  // sDate.WeekDay = RTC_WEEKDAY_MONDAY; // Можно оставить как есть
  // sDate.Month = RTC_MONTH_JANUARY;
  // sDate.Date = 1;
  // sDate.Year = 0;
  // if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) != HAL_OK) { Error_Handler(); }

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
  HAL_Delay(10);
  if (HAL_RTC_SetAlarm_IT(&hrtc, &sAlarm, RTC_FORMAT_BIN) != HAL_OK)
  {
    Error_Handler();
  }
  DEBUG_PRINTF("RTC Alarm set to %02d:%02d\r\n", hours, minutes);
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
  DEBUG_MSG("MCU entering SLEEP mode\r\n");
  HAL_Delay(50); // Даём время на отправку по UART

  // Отключаем периферию
  HAL_I2C_DeInit(&hi2c1);
  HAL_SPI_DeInit(&hspi1);
  HAL_UART_DeInit(&huart2);
  MX_GPIO_DeInit();

  __HAL_RCC_USART2_CLK_DISABLE();
  __HAL_RCC_I2C1_CLK_DISABLE();

  __HAL_RCC_PWR_CLK_ENABLE();

  // Очищаем флаги перед входом в сон
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WUF);
  __HAL_RTC_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);

  // Режим SLEEP (не STOP, чтобы RTC работал без проблем)
  HAL_SuspendTick();
  HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_SLEEPENTRY_WFI);
  HAL_ResumeTick();

  // После пробуждения
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  check_spi_config();
  MX_I2C1_Init();
  // sx1278_reset(&sx1278);
  HAL_StatusTypeDef status = sx1278_init(&sx1278);
  if (status != HAL_OK)
  {
    DEBUG_MSG("LoRa init failed after sleep\r\n");
  }
  DEBUG_MSG("MCU woke up from SLEEP mode\r\n");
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

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM16)
  {
    if (current_state == STATE_WAIT_DATA)
    {
      current_state = STATE_RECEIVE_TIMEOUT;
    }
    else if (current_state == STATE_WAIT_SYNC)
    {
      current_state = STATE_RECEIVE_TIMEOUT; // Таймаут синхронизации
    }
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == DIO0_Pin)
  {
    sx1278_handle_dio0_irq(&sx1278);
    lora_interrupt_flag = 1;
  }
}

void sx1278_rx_callback(uint8_t *buffer, uint8_t size)
{
  DEBUG_MSG("[SX1278 RX Callback]   Received message: \r\n");
  HAL_UART_Transmit(&huart2, buffer, sizeof(buffer), 100);

  rx_buffer = buffer;
  rx_buffer_size = size;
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
  HAL_Init();
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_RTC_Init();
  MX_TIM16_Init(); // Используется для таймаутов

  /* USER CODE BEGIN 2 */
  sx1278.cs_port = NSS_GPIO_Port;
  sx1278.cs_pin = NSS_Pin;
  sx1278.reset_port = RST_GPIO_Port;
  sx1278.reset_pin = RST_Pin;
  sx1278.dio0_port = DIO0_GPIO_Port;
  sx1278.dio0_pin = DIO0_Pin;
  sx1278.hspi = &hspi1;

  HAL_StatusTypeDef lora_status = sx1278_init(&sx1278);
  sx1278_register_rx_callback(&sx1278, sx1278_rx_callback);
  if (lora_status != HAL_OK)
  {
    DEBUG_MSG("LoRa init failed\r\n");
  }

  device_config.rank = 1;                     // Пример: 3
  device_config.network_id = 1;               // Пример: 1
  device_config.buffer_size = 32;             // Размер одной строки данных
  device_config.wait_timeout_ms = 5000;       // 5 sec на ранг
  device_config.sync_wait_timeout_ms = 30000; // 30 sec
  device_config.default_alarm_hours = 0;
  device_config.default_alarm_minutes = 1;
  device_config.wakeup_timeout_ms = 10000; // 10 sec

  this_transmitter = configure_node(device_config.rank, device_config.network_id, device_config.buffer_size);
  if (!this_transmitter)
  {
    DEBUG_MSG("Node configuration failed. Halting.\r\n");
    while (1)
      ;
  }
  current_state = STATE_WAIT_CONFIGURATION;
  sx1278_start_rx_continuous(&sx1278);

  /* USER CODE END 2 */

  /* Infinite loop */
  while (1)
  {
    switch (current_state)
    {
    case STATE_WAIT_CONFIGURATION:
      DEBUG_MSG("STATE_WAIT_CONFIGURATION: Awaiting initial sync...\r\n");
      while (current_state == STATE_WAIT_CONFIGURATION)
      {
        if (lora_interrupt_flag)
        {
          lora_interrupt_flag = 0;
          if ((!rx_buffer) && (rx_buffer_size > 0) && (rx_buffer[0] == MSG_TYPE_SYNC))
          {
            DEBUG_MSG("Received initial SYNC.\r\n");
            process_sync_packet(rx_buffer, rx_buffer_size);
            current_state = STATE_MEASUREMENT; // Начинаем измерения
            break;
          }
          else
          {
            DEBUG_MSG("Received LoRa interrupt, but not a valid SYNC packet.\r\n");
            sx1278_start_rx_continuous(&sx1278);
          }
        }

        // DEBUG_MSG("Going to SLEEP until next event...\r\n");
        // HAL_SuspendTick();
        // HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);
        // HAL_ResumeTick();
      }

      break;

    case STATE_MEASUREMENT:
      DEBUG_MSG("STATE_MEASUREMENT: Checking time for measurement/tx.\r\n");
      // Проверяем, наступило ли время измерения или передачи
      // Используем будильник для передачи
      if (alarm_flag)
      {
        alarm_flag = 0;
        DEBUG_MSG("Alarm triggered, time for transmission.\r\n");
        current_state = STATE_WAIT_DATA; // Переходим к приему/передаче
      }
      else
      {
        // Проверяем, нужно ли делать измерение "сейчас" (условно)
        // В реальности можно использовать таймер для этого, а не цикл
        // uint32_t current_time_ms = time_to_ms(...);
        // if (current_time_ms >= next_measurement_time_ms) {
        //     perform_measurement_and_accumulate();
        //     next_measurement_time_ms += 30 * 60 * 1000; // Следующее измерение
        // }
        // Для простоты, делаем измерение каждый раз в этом состоянии, пока не сработает будильник
        perform_measurement_and_accumulate();
        // Имитация ожидания (в реальности - сон до будильника или таймера измерения)
        HAL_Delay(1000); // Уменьшено для тестирования
      }
      break;

    case STATE_WAIT_DATA:
      DEBUG_MSG("STATE_WAIT_DATA: Receiving data from lower ranks...\r\n");
      HAL_RTC_DeactivateAlarm(&hrtc, RTC_ALARM_A); // Отключаем будильник на время передачи
      HAL_Delay(20);
      RTC_Stop();
      receive_transmit();
      // receive_transmit изменяет состояние на STATE_TRANSMIT или STATE_RECEIVE_TIMEOUT
      if (current_state == STATE_TRANSMIT || current_state == STATE_RECEIVE_TIMEOUT)
      {
        current_state = STATE_WAIT_SYNC; // Перейти к ожиданию синхронизации
      }
      break;

    case STATE_TRANSMIT:
      DEBUG_MSG("STATE_TRANSMIT: Sending accumulated data...\r\n");
      transmit_data(this_transmitter);
      current_state = STATE_WAIT_SYNC; // После передачи ждём синхронизацию
      break;

    case STATE_WAIT_SYNC:
      DEBUG_MSG("STATE_WAIT_SYNC: Awaiting time sync from receiver...\r\n");
      sync_time_with_receiver(device_config.sync_wait_timeout_ms);
      // sync_time_with_receiver устанавливает STATE_MEASUREMENT
      break;

    case STATE_RECEIVE_TIMEOUT:
      // Обрабатывается внутри receive_transmit или sync_time_with_receiver
      DEBUG_MSG("STATE_RECEIVE_TIMEOUT handled.\r\n");
      current_state = STATE_WAIT_SYNC; // Продолжаем цикл, ожидая синхронизацию
      break;

    case STATE_SLEEP:
      // Состояние STATE_SLEEP больше не используется напрямую в FSM, используется сон до будильника/RTC WakeUp
      DEBUG_MSG("STATE_SLEEP: This state is not used directly anymore.\r\n");
      break;

    default:
      DEBUG_MSG("Unknown state, defaulting to STATE_MEASUREMENT.\r\n");
      current_state = STATE_MEASUREMENT;
    }
  }
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
  // ... (остаётся как в оригинале)
  // ВАЖНО: Убедитесь, что RTC использует LSE
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON; // КРИТИЧНО: LSE должен быть включён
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

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV4;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }

  // КРИТИЧНО: Настройка RTC на LSE
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_RTC;
  PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSE; // Используем LSE
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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
  /*sAlarm.AlarmTime.Hours = 0;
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
  }*/

  /** Enable the WakeUp
   */
  /*if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, 20428, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK)
  {
    Error_Handler();
  }*/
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

  HAL_NVIC_SetPriority(EXTI0_1_IRQn, 1, 0); // Приоритет 1 (ниже RTC)
  HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);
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

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, RST_Pin | NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : T_NRST_Pin */
  GPIO_InitStruct.Pin = T_NRST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(T_NRST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DIO0_Pin */
  GPIO_InitStruct.Pin = DIO0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(DIO0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RST_Pin NSS_Pin */
  GPIO_InitStruct.Pin = RST_Pin | NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : LD3_Pin */
  GPIO_InitStruct.Pin = LD3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD3_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);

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
  char *err_msg = "Undefined error with peripherals! \r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)err_msg, strlen(err_msg), 100);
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
