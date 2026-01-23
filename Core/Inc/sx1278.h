/*
 * sx1278.h
 * Minimal SX1278 (LoRa) driver with SPI and DIO0 IRQ support for STM32 HAL.
 * - Provides init, register read/write, start RX continuous, transmit, and
 *   a callback-based receive completion handler that you should call from
 *   `HAL_GPIO_EXTI_Callback` when DIO0 pin fires.
 */

#ifndef SX1278_H
#define SX1278_H

#include "stm32g0xx_hal.h"
#include <stdint.h>

typedef void (*sx1278_rx_cb_t)(uint8_t *payload, uint8_t size);

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    GPIO_TypeDef *reset_port;
    uint16_t reset_pin;
    GPIO_TypeDef *dio0_port;
    uint16_t dio0_pin;
    sx1278_rx_cb_t rx_cb;
} SX1278_HandleTypeDef;

// Public API
HAL_StatusTypeDef sx1278_init(SX1278_HandleTypeDef *dev);
uint8_t sx1278_read_reg(SX1278_HandleTypeDef *dev, uint8_t addr);
HAL_StatusTypeDef sx1278_write_reg(SX1278_HandleTypeDef *dev, uint8_t addr, uint8_t val);
HAL_StatusTypeDef sx1278_reset(SX1278_HandleTypeDef *dev);
HAL_StatusTypeDef sx1278_set_mode(SX1278_HandleTypeDef *dev, uint8_t mode);
HAL_StatusTypeDef sx1278_start_rx_continuous(SX1278_HandleTypeDef *dev);
HAL_StatusTypeDef sx1278_transmit(SX1278_HandleTypeDef *dev, const uint8_t *buf, uint8_t len, uint32_t timeout);
HAL_StatusTypeDef sx1278_setup_for_wakeup(SX1278_HandleTypeDef *dev);
// Call from EXTI callback for DIO0 rising-edge to handle RxDone/TxDone
void sx1278_handle_dio0_irq(SX1278_HandleTypeDef *dev);

// Register user's RX callback
void sx1278_register_rx_callback(SX1278_HandleTypeDef *dev, sx1278_rx_cb_t cb);

#endif // SX1278_H
