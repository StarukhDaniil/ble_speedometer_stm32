#include "lsm6ds3_transport.h"
#include <string.h>

#define SPI_READ_BIT    0x80U
#define SPI_TIMEOUT_MS  10U
#define MAX_READ_BYTES  12U

static HAL_StatusTypeDef transfer(const lsm6ds3_t *dev, uint8_t *tx, uint8_t *rx,
                                  uint16_t length) {
    if (!dev || !dev->spi || !dev->cs_port || !dev->cs_pin) {
        return HAL_ERROR;
    }
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(dev->spi, tx, rx, length, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
    return status;
}

HAL_StatusTypeDef lsm6ds3_read_regs(const lsm6ds3_t *dev, uint8_t reg,
                                    uint8_t *data, uint8_t length) {
    if (!data || !length || length > MAX_READ_BYTES || reg >= SPI_READ_BIT) {
        return HAL_ERROR;
    }
    uint8_t tx[1 + MAX_READ_BYTES] = {reg | SPI_READ_BIT};
    uint8_t rx[sizeof(tx)];
    HAL_StatusTypeDef status = transfer(dev, tx, rx, length + 1U);
    if (status == HAL_OK) {
        memcpy(data, rx + 1, length);
    }
    return status;
}

HAL_StatusTypeDef lsm6ds3_transport_write(const lsm6ds3_t *dev, uint8_t reg, uint8_t value) {
    if (reg >= SPI_READ_BIT) {
        return HAL_ERROR;
    }
    uint8_t tx[] = {reg, value};
    uint8_t rx[sizeof(tx)];
    return transfer(dev, tx, rx, sizeof(tx));
}
