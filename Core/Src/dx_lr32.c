#include "dx_lr32.h"
#include <stdio.h>
#include <string.h>

// @SnnrrYYMMDDhhmmss*CCCC\r\n или @DnnrrYYMMDDhhmmssN...*CCCC\r\n
#define HEADER_SIZE (6U + STAMP_LENGTH)
#define FRAME_SIZE (HEADER_SIZE + NODE_DATA_MAX_LENGTH + 7U)
static UART_HandleTypeDef huart1;

// Сохраняет настройки прозрачного режима, проверенные на двух DX-LR32.
void DX_LR32_UART_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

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
    Error_Handler();
}

// Убирает байты и ошибки, накопившиеся во время STOP.
void radio_flush(void)
{
  __HAL_UART_SEND_REQ(&huart1, UART_RXDATA_FLUSH_REQUEST);
  __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
}

// CRC-16/CCITT-FALSE охватывает весь заголовок и полезную нагрузку.
static uint16_t frame_crc(const char *p, size_t size)
{
  uint16_t crc = 0xFFFF;
  while (size--)
  {
    crc ^= (uint16_t)(uint8_t)*p++ << 8;
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
  }
  return crc;
}

// Отправляет отдельный кадр для каждого исходного узла.
bool radio_send(char type, uint8_t sender, const char *stamp, const char *data)
{
  char line[FRAME_SIZE + 1];
  int n = snprintf(line, sizeof(line), "@%c%02u%02u%s%s", type, NETWORK_ID, sender, stamp, data);
  if (n < 0 || (size_t)n > FRAME_SIZE - 7U)
    return false;
  snprintf(line + n, 8, "*%04X\r\n", frame_crc(line, n));
  return HAL_UART_Transmit(&huart1, (uint8_t *)line, n + 7, 500) == HAL_OK;
}

// Читает две десятичные цифры проверенного заголовка.
static uint8_t pair(const char *s)
{
  return (s[0] - '0') * 10 + s[1] - '0';
}

// Возвращает число дней месяца для календаря RTC (2000–2099).
static unsigned month_days(unsigned year, unsigned month)
{
  static const uint8_t days[] = {31,28,31,30,31,30,31,31,30,31,30,31};
  return days[month - 1] + (month == 2 && year % 4 == 0);
}

// Проверяет календарь и время до обращения к RTC.
static bool valid_stamp(const char *s)
{
  unsigned m = pair(s + 2), d = pair(s + 4);
  return m >= 1 && m <= 12 && d >= 1 &&
         d <= month_days(pair(s), m) &&
         pair(s + 6) < 24 && pair(s + 8) < 60 && pair(s + 10) < 60;
}

// Записывает дату и время приёмника без сброса RTC в полночь.
void radio_set_clock(RTC_HandleTypeDef *rtc, const char *stamp, uint32_t delay_s)
{
  RTC_DateTypeDef date = {.Year = pair(stamp), .Month = pair(stamp + 2), .Date = pair(stamp + 4)};
  // Учитываем задержку слота SYNC, в том числе при переходе через полночь.
  uint32_t seconds = pair(stamp + 6) * 3600U + pair(stamp + 8) * 60U + pair(stamp + 10) + delay_s;
  RTC_TimeTypeDef time = {.Hours = seconds / 3600U % 24U, .Minutes = seconds / 60U % 60U,
                          .Seconds = seconds % 60U};
  if (seconds >= 86400U && ++date.Date > month_days(date.Year, date.Month))
  {
    date.Date = 1;
    if (++date.Month > 12)
    {
      date.Month = 1;
      date.Year = (date.Year + 1U) % 100U;
    }
  }
  static const uint8_t offsets[] = {0,3,2,5,0,3,5,1,4,6,2,4};
  unsigned year = 2000U + date.Year - (date.Month < 3);
  unsigned weekday = (year + year/4 - year/100 + year/400 + offsets[date.Month - 1] + date.Date) % 7;
  date.WeekDay = weekday ? weekday : RTC_WEEKDAY_SUNDAY;
  if (HAL_RTC_SetDate(rtc, &date, RTC_FORMAT_BIN) != HAL_OK ||
      HAL_RTC_SetTime(rtc, &time, RTC_FORMAT_BIN) != HAL_OK)
    Error_Handler();
}

// Считывает обязательное целое поле без переполнения.
static bool field(const char **cursor, char tag, uint32_t limit, uint32_t *value)
{
  const char *s = *cursor;
  if (*s++ != tag || *s < '0' || *s > '9')
    return false;
  uint32_t v = 0;
  do
  {
    unsigned digit = *s++ - '0';
    if (digit > limit || v > (limit - digit) / 10U)
      return false;
    v = v * 10U + digit;
  } while (*s >= '0' && *s <= '9');
  *value = v;
  *cursor = s;
  return true;
}

// Вольты от ADS1115 передаются с тремя знаками после точки.
static bool voltage(const char **cursor, char tag)
{
  const char *s = *cursor;
  if (*s++ != tag)
    return false;
  if (*s == '-')
    ++s;
  if (*s < '0' || *s > '6' || s[1] != '.')
    return false;
  s += 2;
  for (int i = 0; i < 3; ++i, ++s)
    if (*s < '0' || *s > '9')
      return false;
  *cursor = s;
  return true;
}

// Проверяет исходный узел, измерения и один из двух вариантов ответа ИКП.
static bool valid_data(RadioFrame *frame)
{
  const char *s = frame->data;
  uint32_t v;
  if (!field(&s, 'N', 99, &v) || v != NETWORK_ID ||
      !field(&s, 'D', frame->sender, &v) || v == 0)
    return false;
  frame->origin = v;
  if (!voltage(&s, 'V') || !voltage(&s, 'P') || !field(&s, 'E', 2, &v))
    return false;
  if (*s == 'K')
    return field(&s, 'K', 255, &v) && v && field(&s, 'X', 255, &v) && !*s;
  return field(&s, 'I', UINT32_MAX, &v) && field(&s, 'G', UINT16_MAX, &v) &&
         field(&s, 'S', UINT16_MAX, &v) && field(&s, 'W', UINT16_MAX, &v) &&
         field(&s, 'C', 255, &v) && field(&s, '/', 255, &v) &&
         field(&s, 'T', 255, &v) && strlen(s) == 7 &&
         field(&s, 'Z', 999999, &v) && !*s;
}

// Отбрасывает повреждённые кадры, чужую сеть и невозможные ранги.
static bool decode_frame(const char *line, size_t n, RadioFrame *frame)
{
  if (n < HEADER_SIZE + 6 || line[n - 1] != '\r')
    return false;
  size_t end = n - 6;
  char check[6];
  snprintf(check, sizeof(check), "*%04X", frame_crc(line, end));
  if (memcmp(line + end, check, 5) != 0)
    return false;
  for (size_t i = 2; i < HEADER_SIZE; ++i)
    if (line[i] < '0' || line[i] > '9')
      return false;
  if (pair(line + 2) != NETWORK_ID || !valid_stamp(line + 6))
    return false;

  frame->type = line[1];
  frame->sender = pair(line + 4);
  memcpy(frame->stamp, line + 6, STAMP_LENGTH);
  frame->stamp[STAMP_LENGTH] = 0;
  size_t len = end - HEADER_SIZE;
  memcpy(frame->data, line + HEADER_SIZE, len);
  frame->data[len] = 0;
  bool node = frame->sender >= 1 && frame->sender <= MAX_RANK_IN_SUBNET;
  if (frame->type == 'S')
    return len == 0 && (node || frame->sender == RECEIVER_RANK);

  return frame->type == 'D' && node && valid_data(frame);
}

// Собирает поток UART до LF. Новый @ восстанавливает границу после потери байтов.
bool radio_receive(RadioFrame *frame)
{
  static char line[FRAME_SIZE - 1];
  static size_t n;
  static uint32_t last;
  uint8_t byte;
  HAL_StatusTypeDef status = HAL_UART_Receive(&huart1, &byte, 1, 10);
  if (huart1.Instance->ISR & (UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE))
  {
    __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    n = 0;
    return false;
  }
  if (status != HAL_OK)
  {
    if (status != HAL_TIMEOUT || HAL_GetTick() - last > 1000U)
      n = 0;
    return false;
  }
  last = HAL_GetTick();
  if (byte == '@')
    n = 0;
  else if (!n)
    return false;
  if (byte == '\n')
  {
    size_t size = n;
    n = 0;
    return decode_frame(line, size, frame);
  }
  if (n == sizeof(line) || (byte != '\r' && (byte < ' ' || byte > '~')))
    n = 0;
  else
    line[n++] = (char)byte;
  return false;
}
