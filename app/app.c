#include "app.h"
#include "ble.h"
#include "speedometer.h"
#include "stm32wbxx_hal.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

static bool speed_service_ready;
static uint32_t last_sample_ms;

void app_init(void) {
    uint8_t random_bytes[8];
    unsigned int seed = HAL_GetTick();
    if (hci_le_rand(random_bytes) == BLE_STATUS_SUCCESS) {
        memcpy(&seed, random_bytes, sizeof(seed));
    }
    srand(seed);

    speedometer_update();
    last_sample_ms = HAL_GetTick();
    speed_service_ready = true;
}

void app_run_once(void) {
    if (speed_service_ready && HAL_GetTick() - last_sample_ms >= 1000U) {
        last_sample_ms = HAL_GetTick();
        speedometer_update();
    }
}
