#include "app.h"
#include "acceleration.h"
#include "ble_app.h"
#include "lsm6ds3.h"
#include <stdbool.h>

extern SPI_HandleTypeDef hspi1;
static const lsm6ds3_t imu = LSM6DS3_DEVICE(&hspi1);
static bool imu_ready;

void app_init(void) {
    acceleration_begin_calibration();
    imu_ready = lsm6ds3_start_accel(&imu) == HAL_OK;
}

static bool calibration_pressed(void) {
    static bool raw, stable;
    static uint32_t changed_ms;
    bool pressed = HAL_GPIO_ReadPin(CAL_BUTTON_GPIO_Port, CAL_BUTTON_Pin) == GPIO_PIN_RESET;
    uint32_t now = HAL_GetTick();
    if (raw != pressed) {
        raw = pressed;
        changed_ms = now;
    }
    if (stable != raw && now - changed_ms >= 30U) {
        stable = raw;
        return stable;
    }
    return false;
}

void app_run_once(void) {
    if (!imu_ready) return;
    if (calibration_pressed()) {
        acceleration_begin_calibration();
        speedometer_reset();
    }
    lsm6ds3_vector_t sample;
    if (lsm6ds3_read_accel(&imu, &sample) == HAL_OK) {
        lsm6ds3_vector_t filtered = acceleration_filter(sample);
        planar_acceleration_t acceleration;
        if (horizontal_acceleration(filtered, &acceleration)) {
            speedometer_update(acceleration, (float)ACCEL_BLOCK_SAMPLES / LSM6DS3_ACCEL_MAX_HZ);
        }
        lsm6ds3_vector_t corrected = acceleration_corrected(filtered);
        ble_acceleration_sample(corrected.x, corrected.y, corrected.z);
    }
    ble_acceleration_process();
}
