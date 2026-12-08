#include "ble_app.h"

#include "stm32wbxx_hal.h"
#include "ble.h"
#include "custom_stm.h"
#include "speedometer.h"

void ble_speed_payload(uint8_t payload[2]) {
    uint16_t speed = (uint16_t)speedometer_get_speed();
    payload[0] = (uint8_t)speed;
    payload[1] = (uint8_t)(speed >> 8);
}

HAL_StatusTypeDef ble_speed_updated(void) {
    uint8_t payload[2];
    ble_speed_payload(payload);
    if (Custom_STM_App_Update_Char(CUSTOM_STM_SPD, payload) != 0)
        return HAL_ERROR;

    return HAL_OK;
}