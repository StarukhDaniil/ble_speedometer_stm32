#include "ble_app.h"
#include "ble.h"
#include "custom_stm.h"
#include "speedometer.h"
#include "stm32wbxx_hal.h"
#include <stdbool.h>

static float latest_g[3];
static bool have_sample;

void ble_acceleration_sample(float x_g, float y_g, float z_g) {
    latest_g[0] = x_g;
    latest_g[1] = y_g;
    latest_g[2] = z_g;
    have_sample = true;
}

static int16_t acceleration_mg(unsigned axis) {
    float mg = latest_g[axis] * 1000.0f;
    // The sensor range is ±2 g. Round signed samples to the nearest mg.
    return (int16_t)(mg < 0.0f ? mg - 0.5f : mg + 0.5f);
}

void ble_measurement_payload(unsigned characteristic, uint8_t payload[BLE_VALUE_BYTES]) {
    uint16_t bits = characteristic == CUSTOM_STM_SPD ? (uint16_t)speedometer_get_speed()
                                                    : (uint16_t)acceleration_mg(characteristic - CUSTOM_STM_AX);
    payload[0] = (uint8_t)bits;
    payload[1] = (uint8_t)(bits >> 8);
}

void ble_acceleration_process(void) {
    static uint32_t last_publish;
    static unsigned first;
    uint32_t now = HAL_GetTick();
    if (!have_sample || now - last_publish < 100U) return;
    last_publish = now;

    // Rotate priority because only one indication can await confirmation per link.
    for (unsigned i = 0; i < CUSTOM_STM_CHAR_COUNT; ++i) {
        Custom_STM_Char_Opcode_t characteristic = (first + i) % CUSTOM_STM_CHAR_COUNT;
        uint8_t payload[BLE_VALUE_BYTES];
        ble_measurement_payload(characteristic, payload);
        Custom_STM_App_Update_Char(characteristic, payload);
    }
    first = (first + 1) % CUSTOM_STM_CHAR_COUNT;
}
