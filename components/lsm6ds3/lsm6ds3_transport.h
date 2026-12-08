#pragma once

#include "lsm6ds3.h"

HAL_StatusTypeDef lsm6ds3_read_regs(const lsm6ds3_t *dev, uint8_t reg,
                                    uint8_t *data, uint8_t length);
HAL_StatusTypeDef lsm6ds3_transport_write(const lsm6ds3_t *dev, uint8_t reg, uint8_t value);
