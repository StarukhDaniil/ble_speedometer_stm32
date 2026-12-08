#include "app.h"
#include "acceleration.h"
#include <stdbool.h>

extern SPI_HandleTypeDef hspi1;
static const lsm6ds3_t imu = LSM6DS3_DEVICE(&hspi1);
static bool imu_ready;

void app_init(void) {
    imu_ready = lsm6ds3_start_accel_fifo(&imu) == HAL_OK;
}

void app_run_once(void) {
    if (!imu_ready) return;
    // Bound each drain so wireless events also get foreground service.
    for (unsigned i = 0; i < 32; ++i) {
        lsm6ds3_vector_t sample;
        if (lsm6ds3_pop_accel(&imu, &sample) != HAL_OK) break;
        speedometer_update(horizontal_acceleration(sample), 1.0f / LSM6DS3_ACCEL_MAX_HZ);
    }
}
