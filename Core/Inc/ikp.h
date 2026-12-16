/*
 * ikp.h
 * Опрос устройства сопряжения ИКП с системой телеметрии (УС ИКП СТ,
 * ВИО 12.09.21) по RS-485, ModBus RTU. Мы - мастер, устройство - ведомый.
 *
 * Поддерживаемые функции:
 *   CCHECK       (0x16) - глубина и средняя скорость коррозии
 *   CCHECKVIR    (0x23) - глубина и средняя виртуальная скорость коррозии
 *   CCHECKWSD    (0x2F) - расчёт без возврата результата (ответ - эхо запроса)
 *   CCHECKVIRWSD (0x30) - виртуальный расчёт без возврата результата (эхо)
 *
 * Формат RTU: 8N1, CRC16 (полином 0xA001, начальное 0xFFFF), младшим байтом вперёд.
 * Многобайтные поля данных передаются старшим байтом вперёд.
 */

#ifndef IKP_H
#define IKP_H

#include "stm32g0xx_hal.h"
#include <stdint.h>
#include <stddef.h>

#define IKP_FN_CCHECK       0x16U
#define IKP_FN_CCHECKVIR    0x23U
#define IKP_FN_CCHECKWSD    0x2FU
#define IKP_FN_CCHECKVIRWSD 0x30U

#define IKP_RESPONSE_TIMEOUT_MS  1000U // п. 6.3.1: нет ответа за 1 с - связи нет
#define IKP_INTER_FRAME_PAUSE_MS 100U  // п. 6.3.3: пауза между пакетами не менее 100 мс

// Коды аварий ведомого (п. 6.3.3.15)
typedef enum {
    IKP_EXC_ILLEGAL_FUNCTION   = 1,
    IKP_EXC_NO_INDICATOR       = 3,  // ИКП не подключен
    IKP_EXC_ROM_VERIFY         = 4,
    IKP_EXC_BAUD_UNSUPPORTED   = 5,
    IKP_EXC_TYPE_UNSUPPORTED   = 6,
    IKP_EXC_NOT_INITIALIZED    = 7,  // ИКП не инициализирован
    IKP_EXC_BAD_DATE           = 8,  // текущая дата некорректна
    IKP_EXC_CELLS_UNDETERMINED = 9,
    IKP_EXC_REG_READ_ONLY      = 10,
    IKP_EXC_REG_RESERVED       = 11,
    IKP_EXC_TOO_MANY_REGS      = 12,
    IKP_EXC_BAD_REG_ADDR       = 13,
} IKP_ExceptionCode;

typedef enum {
    IKP_OK = 0,
    IKP_ERR_PARAM,     // неверные аргументы (адрес 0, некорректная дата)
    IKP_ERR_TX,        // ошибка передачи по UART
    IKP_ERR_TIMEOUT,   // ответ не получен или получен не полностью
    IKP_ERR_CRC,       // неверная контрольная сумма ответа
    IKP_ERR_FRAME,     // чужой адрес/функция или эхо не совпало с запросом
    IKP_ERR_EXCEPTION, // ведомый вернул код аварии, см. last_exception
} IKP_Status;

typedef struct {
    UART_HandleTypeDef *huart;   // UART, настроенный на 8N1 и скорость ведомого
    GPIO_TypeDef *de_port;       // DE/~RE трансивера RS-485; NULL - автонаправление
    uint16_t de_pin;
    uint8_t address;             // адрес ведомого: 1..247 (255 - заводской/режим конфигурирования)
    uint8_t last_exception;      // код аварии из последнего ответа (0 - не было)
    uint32_t last_exchange_tick; // для выдерживания паузы между пакетами
} IKP_HandleTypeDef;

typedef struct {
    uint8_t year;  // год - 2000
    uint8_t month; // 1..12
    uint8_t day;   // 1..31
} IKP_Date;

// Ответ на CCHECK / CCHECKVIR. Общие поля у обоих ответов совпадают, поэтому один объект
// можно заполнить обеими функциями: ikp_check пишет speed_um_year, ikp_check_virtual -
// virtual_speed_um_year.
typedef struct {
    IKP_Status status;              // результат последнего запроса
    uint8_t exception;              // код аварии ведомого при status == IKP_ERR_EXCEPTION
    uint32_t id;                    // ID - идентификационный номер индикатора
    uint16_t depth_um;              // DEEP - общая глубина коррозии, мкм
    uint16_t speed_um_year;         // SPEEDC - средняя скорость коррозии, мкм/год (CCHECK)
    uint16_t virtual_speed_um_year; // SPEEDCV - средняя виртуальная скорость, мкм/год (CCHECKVIR)
    uint8_t corroded_cells;         // NEIC - количество скорродировавших элементов индикации
    uint8_t total_cells;            // NEI - общее количество элементов индикации (сканируемое+1)
    uint8_t type;                   // TYPE - тип ИКП
    IKP_Date init_date;             // YEARI/MONTHI/DAYI - дата инициализации ИКП
} IKP_CheckResult;

void ikp_init(IKP_HandleTypeDef *dev);

// Чтение глубины и средней скорости коррозии на дату date (CCHECK, 0x16)
IKP_Status ikp_check(IKP_HandleTypeDef *dev, const IKP_Date *date, IKP_CheckResult *result);
// Чтение глубины и средней виртуальной скорости коррозии на дату date (CCHECKVIR, 0x23)
IKP_Status ikp_check_virtual(IKP_HandleTypeDef *dev, const IKP_Date *date, IKP_CheckResult *result);
// Команда расчёта с сохранением во внутренних регистрах ведомого (CCHECKWSD, 0x2F)
IKP_Status ikp_check_wsd(IKP_HandleTypeDef *dev, const IKP_Date *date);
// Команда виртуального расчёта с сохранением во внутренних регистрах (CCHECKVIRWSD, 0x30)
IKP_Status ikp_check_virtual_wsd(IKP_HandleTypeDef *dev, const IKP_Date *date);

/*
 * Сериализация результата в текстовый фрагмент пакета данных (в стиле полей N/D/V/P/E):
 *   успех:  I<id>G<глубина>S<скорость>W<вирт.скорость>C<NEIC>/<NEI>T<тип>Z<ГГММДД иниц.>
 *           например "I123456G300S42W55C3/9T1Z240517"
 *   ошибка: K<IKP_Status>X<код аварии>, например "K6X8" (авария 8 - некорректная дата)
 * Возвращает длину строки без '\0' или 0, если не хватило места
 * (IKP_SERIALIZED_MAX_LEN достаточно для любых значений).
 */
#define IKP_SERIALIZED_MAX_LEN 52U
size_t ikp_serialize(const IKP_CheckResult *result, char *buf, size_t buf_len);

uint16_t ikp_crc16(const uint8_t *data, size_t len);

#endif // IKP_H
