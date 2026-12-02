#include "ble_app.h"

#include "stm32wbxx_hal.h"
#include "ble.h"
#include "custom_stm.h"
#include "speedometer.h"

HAL_StatusTypeDef ble_speed_updated() {
    int16_t speed = speedometer_get_speed();

    uint8_t payload[2] = {
        speed & 0xFF,
        (speed >> 8) & 0xFF,
    };

    if (Custom_STM_App_Update_Char(CUSTOM_STM_SPD, payload) != 0)
        return HAL_ERROR;

    return HAL_OK;
}