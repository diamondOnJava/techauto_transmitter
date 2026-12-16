/*
 * ikp.c
 * Опрос устройства сопряжения ИКП с системой телеметрии по ModBus RTU.
 * Описание протокола - в ikp.h.
 */

#include "ikp.h"
#include <stdio.h>
#include <string.h>

#define IKP_DATE_REQ_LEN    7U  // ADR FN YEAR MONTH DAY CRClo CRChi
#define IKP_CHECK_RESP_LEN  18U // ADR FN ID[4] DEEP[2] SPEED[2] NEIC NEI TYPE YEARI MONTHI DAYI CRC[2]
#define IKP_EXC_RESP_LEN    5U  // ADR FN|0x80 CODE CRClo CRChi
#define IKP_EXC_FLAG        0x80U

uint16_t ikp_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++)
        {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}

void ikp_init(IKP_HandleTypeDef *dev)
{
    dev->last_exception = 0;
    // Первый запрос сразу после старта не должен ждать паузу между пакетами
    dev->last_exchange_tick = HAL_GetTick() - IKP_INTER_FRAME_PAUSE_MS;
    if (dev->de_port)
    {
        HAL_GPIO_WritePin(dev->de_port, dev->de_pin, GPIO_PIN_RESET); // приём
    }
}

static void ikp_set_tx(IKP_HandleTypeDef *dev, int enable)
{
    if (dev->de_port)
    {
        HAL_GPIO_WritePin(dev->de_port, dev->de_pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

// Время приёма n байт на текущей скорости (11 бит на символ с запасом) плюс допуск
static uint32_t ikp_bytes_timeout_ms(IKP_HandleTypeDef *dev, uint32_t n)
{
    uint32_t baud = dev->huart->Init.BaudRate;
    if (baud == 0)
        baud = 1200;
    return (n * 11000U) / baud + 20U;
}

static void ikp_flush_rx(IKP_HandleTypeDef *dev)
{
    __HAL_UART_CLEAR_FLAG(dev->huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
    __HAL_UART_SEND_REQ(dev->huart, UART_RXDATA_FLUSH_REQUEST);
}

static int ikp_date_valid(const IKP_Date *date)
{
    return date && date->month >= 1 && date->month <= 12 && date->day >= 1 && date->day <= 31;
}

/*
 * Отправляет запрос и принимает ответ длиной resp_len (нормальный ответ)
 * или IKP_EXC_RESP_LEN (аварийный ответ). Проверяет адрес, CRC и код функции.
 */
static IKP_Status ikp_transact(IKP_HandleTypeDef *dev, const uint8_t *req, uint8_t req_len,
                               uint8_t *resp, uint8_t resp_len)
{
    dev->last_exception = 0;

    uint32_t elapsed = HAL_GetTick() - dev->last_exchange_tick;
    if (elapsed < IKP_INTER_FRAME_PAUSE_MS)
    {
        HAL_Delay(IKP_INTER_FRAME_PAUSE_MS - elapsed);
    }

    ikp_flush_rx(dev);

    // HAL_UART_Transmit дожидается флага TC, поэтому DE снимается после последнего стоп-бита
    ikp_set_tx(dev, 1);
    HAL_StatusTypeDef st = HAL_UART_Transmit(dev->huart, (uint8_t *)req, req_len,
                                             ikp_bytes_timeout_ms(dev, req_len));
    ikp_set_tx(dev, 0);
    if (st != HAL_OK)
    {
        dev->last_exchange_tick = HAL_GetTick();
        return IKP_ERR_TX;
    }

    // Адрес и код функции: по ним понятно, нормальный это ответ или аварийный
    st = HAL_UART_Receive(dev->huart, resp, 2, IKP_RESPONSE_TIMEOUT_MS + ikp_bytes_timeout_ms(dev, 2));
    uint8_t expected_len = (st == HAL_OK && (resp[1] & IKP_EXC_FLAG)) ? IKP_EXC_RESP_LEN : resp_len;
    if (st == HAL_OK)
    {
        st = HAL_UART_Receive(dev->huart, resp + 2, expected_len - 2,
                              ikp_bytes_timeout_ms(dev, expected_len - 2));
    }
    dev->last_exchange_tick = HAL_GetTick();
    if (st != HAL_OK)
    {
        return IKP_ERR_TIMEOUT;
    }

    uint16_t crc = ikp_crc16(resp, expected_len - 2);
    if (resp[expected_len - 2] != (uint8_t)(crc & 0xFF) || resp[expected_len - 1] != (uint8_t)(crc >> 8))
    {
        return IKP_ERR_CRC;
    }
    if (resp[0] != req[0])
    {
        return IKP_ERR_FRAME;
    }
    if (resp[1] == (req[1] | IKP_EXC_FLAG))
    {
        dev->last_exception = resp[2];
        return IKP_ERR_EXCEPTION;
    }
    if (resp[1] != req[1])
    {
        return IKP_ERR_FRAME;
    }
    return IKP_OK;
}

static uint8_t ikp_build_date_request(IKP_HandleTypeDef *dev, uint8_t fn, const IKP_Date *date, uint8_t *buf)
{
    buf[0] = dev->address;
    buf[1] = fn;
    buf[2] = date->year;
    buf[3] = date->month;
    buf[4] = date->day;
    uint16_t crc = ikp_crc16(buf, 5);
    buf[5] = (uint8_t)(crc & 0xFF);
    buf[6] = (uint8_t)(crc >> 8);
    return IKP_DATE_REQ_LEN;
}

static IKP_Status ikp_check_common(IKP_HandleTypeDef *dev, uint8_t fn, const IKP_Date *date, IKP_CheckResult *result)
{
    if (!result)
    {
        return IKP_ERR_PARAM;
    }
    result->exception = 0;
    if (!dev || dev->address == 0 || !ikp_date_valid(date))
    {
        result->status = IKP_ERR_PARAM;
        return IKP_ERR_PARAM;
    }

    uint8_t req[IKP_DATE_REQ_LEN];
    uint8_t resp[IKP_CHECK_RESP_LEN];
    uint8_t req_len = ikp_build_date_request(dev, fn, date, req);

    IKP_Status status = ikp_transact(dev, req, req_len, resp, sizeof(resp));
    result->status = status;
    result->exception = dev->last_exception;
    if (status != IKP_OK)
    {
        return status;
    }

    uint16_t speed = (uint16_t)((resp[8] << 8) | resp[9]);
    if (fn == IKP_FN_CCHECKVIR)
        result->virtual_speed_um_year = speed;
    else
        result->speed_um_year = speed;

    result->id = ((uint32_t)resp[2] << 24) | ((uint32_t)resp[3] << 16) | ((uint32_t)resp[4] << 8) | resp[5];
    result->depth_um = (uint16_t)((resp[6] << 8) | resp[7]);
    result->corroded_cells = resp[10];
    result->total_cells = resp[11];
    result->type = resp[12];
    result->init_date.year = resp[13];
    result->init_date.month = resp[14];
    result->init_date.day = resp[15];
    return IKP_OK;
}

// В случае нормальной обработки ведомый возвращает тот же фрейм
static IKP_Status ikp_command_common(IKP_HandleTypeDef *dev, uint8_t fn, const IKP_Date *date)
{
    if (!dev || dev->address == 0 || !ikp_date_valid(date))
    {
        return IKP_ERR_PARAM;
    }

    uint8_t req[IKP_DATE_REQ_LEN];
    uint8_t resp[IKP_DATE_REQ_LEN];
    uint8_t req_len = ikp_build_date_request(dev, fn, date, req);

    IKP_Status status = ikp_transact(dev, req, req_len, resp, sizeof(resp));
    if (status != IKP_OK)
    {
        return status;
    }
    return memcmp(req, resp, req_len) == 0 ? IKP_OK : IKP_ERR_FRAME;
}

IKP_Status ikp_check(IKP_HandleTypeDef *dev, const IKP_Date *date, IKP_CheckResult *result)
{
    return ikp_check_common(dev, IKP_FN_CCHECK, date, result);
}

IKP_Status ikp_check_virtual(IKP_HandleTypeDef *dev, const IKP_Date *date, IKP_CheckResult *result)
{
    return ikp_check_common(dev, IKP_FN_CCHECKVIR, date, result);
}

IKP_Status ikp_check_wsd(IKP_HandleTypeDef *dev, const IKP_Date *date)
{
    return ikp_command_common(dev, IKP_FN_CCHECKWSD, date);
}

IKP_Status ikp_check_virtual_wsd(IKP_HandleTypeDef *dev, const IKP_Date *date)
{
    return ikp_command_common(dev, IKP_FN_CCHECKVIRWSD, date);
}

size_t ikp_serialize(const IKP_CheckResult *result, char *buf, size_t buf_len)
{
    if (!result || !buf || buf_len == 0)
    {
        return 0;
    }

    int len;
    if (result->status == IKP_OK)
    {
        len = snprintf(buf, buf_len, "I%luG%uS%uW%uC%u/%uT%uZ%02u%02u%02u",
                       (unsigned long)result->id, result->depth_um, result->speed_um_year,
                       result->virtual_speed_um_year, result->corroded_cells, result->total_cells,
                       result->type, result->init_date.year, result->init_date.month,
                       result->init_date.day);
    }
    else
    {
        len = snprintf(buf, buf_len, "K%uX%u", (unsigned)result->status, result->exception);
    }

    if (len < 0 || (size_t)len >= buf_len)
    {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)len;
}
