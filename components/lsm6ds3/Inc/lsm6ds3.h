#pragma once

#include "lsm6ds3_config.h"
#include "stm32wbxx_hal.h"

typedef enum {
    LSM6DS3_12_5_HZ = 1, LSM6DS3_26_HZ, LSM6DS3_52_HZ, LSM6DS3_104_HZ,
    LSM6DS3_208_HZ, LSM6DS3_416_HZ, LSM6DS3_833_HZ, LSM6DS3_1660_HZ,
} lsm6ds3_rate_t;

typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
} lsm6ds3_t;

// Example: lsm6ds3_t imu = LSM6DS3_DEVICE(&hspi1);
// Use an initialized 8-bit, MSB-first, four-wire SPI master, software NSS,
// mode 0 or 3, at up to 10 MHz. Serialize calls on the same SPI bus.
#define LSM6DS3_DEVICE(handle) { (handle), LSM6DS3_CS_PORT, LSM6DS3_CS_PIN }

typedef struct {
    float x, y, z;
} lsm6ds3_vector_t;

typedef struct {
    lsm6ds3_vector_t gyro_dps;
    lsm6ds3_vector_t accel_g;
} lsm6ds3_sample_t;

// Probe and reset the sensor, then configure both channels at the given rate
// with ranges of ±2 g and ±245 dps. Stop timed sampling before reconfiguring.
HAL_StatusTypeDef lsm6ds3_configure(const lsm6ds3_t *dev, lsm6ds3_rate_t rate);

HAL_StatusTypeDef lsm6ds3_read(const lsm6ds3_t *dev, lsm6ds3_sample_t *out);

// Start after configure. The driver owns TIM2 and its IRQ until stopped.
// Keep the device alive and APB1 clock stable. Call these APIs from foreground.
HAL_StatusTypeDef lsm6ds3_start_timed(const lsm6ds3_t *dev);
void lsm6ds3_stop_timed(const lsm6ds3_t *dev);
// Call each main-loop iteration. HAL_OK supplies a sample, HAL_BUSY means idle.
// Multiple ticks before service coalesce into one read of the latest sample.
HAL_StatusTypeDef lsm6ds3_process(const lsm6ds3_t *dev, lsm6ds3_sample_t *out);

#define LSM6DS3_ACCEL_MAX_HZ 6660U
HAL_StatusTypeDef lsm6ds3_start_accel(const lsm6ds3_t *dev);
// Read the latest XYZ registers. HAL_BUSY means no fresh acceleration.
HAL_StatusTypeDef lsm6ds3_read_accel(const lsm6ds3_t *dev, lsm6ds3_vector_t *out);
