#pragma once

#include "stm32wbxx_hal.h"

HAL_StatusTypeDef ble_speed_updated(void);
void ble_speed_payload(uint8_t payload[2]);
