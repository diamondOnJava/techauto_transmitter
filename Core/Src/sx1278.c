/*
 * sx1278.c
 * Minimal SX1278 driver (LoRa) using STM32 HAL SPI.
 * Designed for clarity and IRQ-friendly operation.
 */

#include "sx1278.h"
#include <string.h>

// SX1278 registers used (small subset)
#define REG_FIFO               0x00
#define REG_OP_MODE            0x01
#define REG_FR_MSB             0x06
#define REG_FR_MID             0x07
#define REG_FR_LSB             0x08
#define REG_PA_CONFIG          0x09
#define REG_OCP                0x0B
#define REG_LNA                0x0C
#define REG_RX_NB_BYTES        0x13
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_FIFO_ADDR_PTR      0x0D
#define REG_IRQ_FLAGS          0x12
#define REG_PAYLOAD_LENGTH     0x22
#define REG_MODEM_CONFIG_1     0x1D
#define REG_MODEM_CONFIG_2     0x1E
#define REG_SYMB_TIMEOUT_LSB   0x1F
#define REG_VERSION            0x42

// IRQ flags
#define IRQ_RX_DONE            0x40
#define IRQ_PAYLOAD_CRC_ERROR  0x20
#define IRQ_TX_DONE            0x08

static inline void cs_low(SX1278_HandleTypeDef *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
}
static inline void cs_high(SX1278_HandleTypeDef *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

uint8_t sx1278_read_reg(SX1278_HandleTypeDef *dev, uint8_t addr)
{
    uint8_t tx[2];
    uint8_t rx[2];
    tx[0] = addr & 0x7F; // MSB=0 for read
    tx[1] = 0x00;

    cs_low(dev);
    HAL_SPI_TransmitReceive(dev->hspi, tx, rx, 2, 100);
    cs_high(dev);

    return rx[1];
}

HAL_StatusTypeDef sx1278_write_reg(SX1278_HandleTypeDef *dev, uint8_t addr, uint8_t val)
{
    uint8_t tx[2];
    tx[0] = addr | 0x80; // MSB=1 for write
    tx[1] = val;

    cs_low(dev);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(dev->hspi, tx, 2, 100);
    cs_high(dev);
    return st;
}

HAL_StatusTypeDef sx1278_reset(SX1278_HandleTypeDef *dev)
{
    // Active low reset
    HAL_GPIO_WritePin(dev->reset_port, dev->reset_pin, GPIO_PIN_RESET);
    HAL_Delay(2);
    HAL_GPIO_WritePin(dev->reset_port, dev->reset_pin, GPIO_PIN_SET);
    HAL_Delay(5);
    return HAL_OK;
}

HAL_StatusTypeDef sx1278_set_mode(SX1278_HandleTypeDef *dev, uint8_t mode)
{
    // mode: value for the mode bits (bits 2:0) and LongRangeMode bit must be set for LoRa
    // Caller is responsible to keep LongRangeMode bit set (0x80)
    return sx1278_write_reg(dev, REG_OP_MODE, mode);
}

HAL_StatusTypeDef sx1278_init(SX1278_HandleTypeDef *dev)
{
    if (!dev || !dev->hspi) return HAL_ERROR;

    // Reset device
    sx1278_reset(dev);

    // Check version
    uint8_t ver = sx1278_read_reg(dev, REG_VERSION);
    if (ver == 0x00 || ver == 0xFF) {
        return HAL_ERROR; // SPI/board wiring error or no response
    }

    // Put in sleep, long-range mode
    sx1278_write_reg(dev, REG_OP_MODE, 0x80 | 0x00); // LongRangeMode + Sleep

    // Set frequency to 433.5 MHz (для SX1278 433.5 MHz)
    // FRF = (Fx * 2^19) / Fosc = (433.5 * 2^19) / 32 = 34969600 = 0x215A300
    sx1278_write_reg(dev, REG_FR_MSB, 0x6C);   // 0x6C = 108
    sx1278_write_reg(dev, REG_FR_MID, 0x80);   // 0x80 = 128  
    sx1278_write_reg(dev, REG_FR_LSB, 0x00);   // 0x00 = 0

    // Basic modem config for 125kHz BW, SF7, CRC on
    sx1278_write_reg(dev, REG_MODEM_CONFIG_1, 0x72); // BW=125kHz, CR=4/5
    sx1278_write_reg(dev, REG_MODEM_CONFIG_2, 0x74); // SF7, RxPayloadCRCOn
    sx1278_write_reg(dev, REG_SYMB_TIMEOUT_LSB, 0x08); // Символьный таймаут

    // Set LNA, PA, etc. minimal defaults
    sx1278_write_reg(dev, REG_LNA, 0x23);
    sx1278_write_reg(dev, REG_PA_CONFIG, 0x8F); // PA_BOOST max

    // Clear IRQ flags
    sx1278_write_reg(dev, REG_IRQ_FLAGS, 0xFF);

    // Put standby
    sx1278_write_reg(dev, REG_OP_MODE, 0x80 | 0x01);

    return HAL_OK;
}


HAL_StatusTypeDef sx1278_start_rx_continuous(SX1278_HandleTypeDef *dev)
{
    // Clear IRQs
    sx1278_write_reg(dev, REG_IRQ_FLAGS, 0xFF);
    // Set FIFO addr ptr to rx base (optional)
    // Put into RX continuous (LongRangeMode + 0x05)
    return sx1278_write_reg(dev, REG_OP_MODE, 0x80 | 0x05);
}

HAL_StatusTypeDef sx1278_transmit(SX1278_HandleTypeDef *dev, const uint8_t *buf, uint8_t len, uint32_t timeout)
{
    if (len == 0 || len > 255) return HAL_ERROR;

    // Standby mode
    sx1278_write_reg(dev, REG_OP_MODE, 0x80 | 0x01);
    
    // Set FIFO addr ptr to TX base
    sx1278_write_reg(dev, REG_FIFO_ADDR_PTR, 0x80); // TX base pointer
    sx1278_write_reg(dev, REG_PAYLOAD_LENGTH, len);

    // Write payload to FIFO
    cs_low(dev);
    uint8_t header = REG_FIFO | 0x80;
    HAL_SPI_Transmit(dev->hspi, &header, 1, 100);
    HAL_SPI_Transmit(dev->hspi, (uint8_t *)buf, len, 200);
    cs_high(dev);

    // Clear IRQ flags
    sx1278_write_reg(dev, REG_IRQ_FLAGS, 0xFF);

    // Set mode to TX
    sx1278_write_reg(dev, REG_OP_MODE, 0x80 | 0x03);

    // Wait for TX done
    uint32_t start = HAL_GetTick();
    while (1) {
        uint8_t flags = sx1278_read_reg(dev, REG_IRQ_FLAGS);
        if (flags & IRQ_TX_DONE) {
            sx1278_write_reg(dev, REG_IRQ_FLAGS, IRQ_TX_DONE);
            break;
        }
        if ((HAL_GetTick() - start) > timeout) {
            sx1278_write_reg(dev, REG_IRQ_FLAGS, 0xFF);
            return HAL_TIMEOUT;
        }
        HAL_Delay(1);
    }
    
    // Return to standby
    sx1278_write_reg(dev, REG_OP_MODE, 0x80 | 0x01);
    return HAL_OK;
}


void sx1278_register_rx_callback(SX1278_HandleTypeDef *dev, sx1278_rx_cb_t cb)
{
    if (dev) dev->rx_cb = cb;
}

// Helper to read a payload from FIFO when RxDone
// Исправленная версия sx1278_read_payload
static void sx1278_read_payload(SX1278_HandleTypeDef *dev)
{
    uint8_t nb = sx1278_read_reg(dev, REG_RX_NB_BYTES);
    if (nb == 0) return;

    // Set FIFO addr to current RX
    uint8_t rxAddr = sx1278_read_reg(dev, REG_FIFO_RX_CURRENT_ADDR);
    sx1278_write_reg(dev, REG_FIFO_ADDR_PTR, rxAddr);

    // Read FIFO bytes
    cs_low(dev);
    uint8_t header = REG_FIFO & 0x7F; // read
    HAL_SPI_Transmit(dev->hspi, &header, 1, 100);
    uint8_t buf[255];
    memset(buf, 0, sizeof(buf));
    HAL_SPI_Receive(dev->hspi, buf, nb, 200);
    cs_high(dev);

    // ИСПРАВЛЕНО: Проверка CRC перед вызовом callback
    uint8_t irq_flags = sx1278_read_reg(dev, REG_IRQ_FLAGS);
    if (!(irq_flags & IRQ_PAYLOAD_CRC_ERROR)) {
        if (dev->rx_cb) dev->rx_cb(buf, nb);
    }
    
    // Clear IRQ flags
    sx1278_write_reg(dev, REG_IRQ_FLAGS, 0xFF);
}


void sx1278_handle_dio0_irq(SX1278_HandleTypeDef *dev)
{
    if (!dev) return;
    // Read IRQ flags
    uint8_t flags = sx1278_read_reg(dev, REG_IRQ_FLAGS);
    // RxDone
    if (flags & IRQ_RX_DONE) {
        // Check CRC
        if (flags & IRQ_PAYLOAD_CRC_ERROR) {
            // Clear CRC error
            sx1278_write_reg(dev, REG_IRQ_FLAGS, IRQ_PAYLOAD_CRC_ERROR);
        } else {
            // Read payload and call callback
            sx1278_read_payload(dev);
            // Clear RxDone
            sx1278_write_reg(dev, REG_IRQ_FLAGS, IRQ_RX_DONE);
        }
    }
    // TxDone -> could signal user if needed
    if (flags & IRQ_TX_DONE) {
        sx1278_write_reg(dev, REG_IRQ_FLAGS, IRQ_TX_DONE);
    }
}

HAL_StatusTypeDef sx1278_setup_for_wakeup(SX1278_HandleTypeDef *dev)
{
    sx1278_write_reg(dev, 0x40, 0x00);
    sx1278_write_reg(dev, REG_OP_MODE, 0x80 | 0x05);
    return sx1278_write_reg(dev, REG_IRQ_FLAGS, 0xFF);
}

