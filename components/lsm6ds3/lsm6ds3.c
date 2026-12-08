#include "lsm6ds3_transport.h"
#include <stdbool.h>

enum {
    WHO_AM_I = 0x0F, CTRL1_XL, CTRL2_G, CTRL3_C,
    OUTX_L_G = 0x22,
};

#define DEVICE_ID          0x69U
#define SW_RESET           0x01U
#define BDU_AND_IF_INC     0x44U
#define GYRO_DPS_PER_LSB   0.00875f
#define ACCEL_G_PER_LSB    0.000061f
static const lsm6ds3_t *timed_device;
static volatile bool sample_pending;

static HAL_StatusTypeDef set_rate(const lsm6ds3_t *dev, uint8_t rate) {
    uint8_t value = rate << 4;
    HAL_StatusTypeDef status = lsm6ds3_transport_write(dev, CTRL1_XL, value);
    if (status == HAL_OK) {
        status = lsm6ds3_transport_write(dev, CTRL2_G, value);
        if (status != HAL_OK) {
            lsm6ds3_transport_write(dev, CTRL1_XL, 0);
        }
    }
    return status;
}

HAL_StatusTypeDef lsm6ds3_configure(const lsm6ds3_t *dev, lsm6ds3_rate_t rate) {
    if (rate < LSM6DS3_12_5_HZ || rate > LSM6DS3_1660_HZ) {
        return HAL_ERROR;
    }
    if (timed_device && timed_device == dev) {
        return HAL_BUSY;
    }
    uint8_t value;
    HAL_StatusTypeDef status = lsm6ds3_read_regs(dev, WHO_AM_I, &value, 1);
    if (status != HAL_OK) {
        return status;
    }
    if (value != DEVICE_ID) {
        return HAL_ERROR;
    }
    status = lsm6ds3_transport_write(dev, CTRL3_C, SW_RESET);
    if (status != HAL_OK) {
        return status;
    }
    uint32_t start = HAL_GetTick();
    do {
        status = lsm6ds3_read_regs(dev, CTRL3_C, &value, 1);
        if (status != HAL_OK) {
            return status;
        }
        if (!(value & SW_RESET)) {
            status = lsm6ds3_transport_write(dev, CTRL3_C, BDU_AND_IF_INC);
            return status == HAL_OK ? set_rate(dev, rate) : status;
        }
    } while (HAL_GetTick() - start < 100U);
    return HAL_TIMEOUT;
}

static float axis(const uint8_t *bytes, float scale) {
    int16_t raw = (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
    return raw * scale;
}

static lsm6ds3_vector_t vector(const uint8_t *bytes, float scale) {
    return (lsm6ds3_vector_t){axis(bytes, scale), axis(bytes + 2, scale), axis(bytes + 4, scale)};
}

static void decode_pair(const uint8_t *bytes, lsm6ds3_sample_t *out) {
    out->gyro_dps = vector(bytes, GYRO_DPS_PER_LSB);
    out->accel_g = vector(bytes + 6, ACCEL_G_PER_LSB);
}

HAL_StatusTypeDef lsm6ds3_read(const lsm6ds3_t *dev, lsm6ds3_sample_t *out) {
    uint8_t bytes[12];
    if (!out) {
        return HAL_ERROR;
    }
    HAL_StatusTypeDef status = lsm6ds3_read_regs(dev, OUTX_L_G, bytes, sizeof(bytes));
    if (status == HAL_OK) {
        decode_pair(bytes, out);
    }
    return status;
}

HAL_StatusTypeDef lsm6ds3_start_timed(const lsm6ds3_t *dev) {
    static const uint16_t rate_times_two[] = {0, 25, 52, 104, 208, 416, 832, 1666, 3320};
    if (timed_device) {
        return HAL_BUSY;
    }
    uint8_t controls[2];
    HAL_StatusTypeDef status = lsm6ds3_read_regs(dev, CTRL1_XL, controls, sizeof(controls));
    if (status != HAL_OK) {
        return status;
    }
    unsigned rate = controls[0] >> 4;
    if (!rate || rate > LSM6DS3_1660_HZ || rate != (controls[1] >> 4)) {
        return HAL_ERROR;
    }
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE1_2) {
        clock *= 2U;
    }
    uint32_t divisor = rate_times_two[rate];
    uint32_t ticks = (2U * clock + divisor / 2U) / divisor;
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM2_FORCE_RESET();
    __HAL_RCC_TIM2_RELEASE_RESET();
    TIM2->ARR = ticks - 1U;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    sample_pending = false;
    timed_device = dev;
    HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
    HAL_NVIC_SetPriority(TIM2_IRQn, 15, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->CR1 = TIM_CR1_CEN;
    return HAL_OK;
}

void TIM2_IRQHandler(void) {
    TIM2->SR = 0;
    sample_pending = true;
}

void lsm6ds3_stop_timed(const lsm6ds3_t *dev) {
    if (dev && dev == timed_device) {
        HAL_NVIC_DisableIRQ(TIM2_IRQn);
        TIM2->CR1 = 0;
        TIM2->DIER = 0;
        TIM2->SR = 0;
        HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
        __HAL_RCC_TIM2_CLK_DISABLE();
        timed_device = NULL;
        sample_pending = false;
    }
}



HAL_StatusTypeDef lsm6ds3_process(const lsm6ds3_t *dev, lsm6ds3_sample_t *out) {
    if (!dev || dev != timed_device || !out) {
        return HAL_ERROR;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool pending = sample_pending;
    sample_pending = false;
    __set_PRIMASK(mask);
    return pending ? lsm6ds3_read(dev, out) : HAL_BUSY;
}

HAL_StatusTypeDef lsm6ds3_start_accel_fifo(const lsm6ds3_t *dev) {
    // Reset using the normal probe path, then select accel-only, no decimation.
    HAL_StatusTypeDef st = lsm6ds3_configure(dev, LSM6DS3_12_5_HZ);
    if (st == HAL_OK) st = lsm6ds3_transport_write(dev, CTRL2_G, 0);
    if (st == HAL_OK) st = lsm6ds3_transport_write(dev, CTRL1_XL, 0xA0);
    if (st == HAL_OK) st = lsm6ds3_transport_write(dev, 0x08, 1); // FIFO_CTRL3
    if (st == HAL_OK) st = lsm6ds3_transport_write(dev, 0x0A, 0x56); // 6.66 kHz, continuous
    return st;
}

HAL_StatusTypeDef lsm6ds3_pop_accel(const lsm6ds3_t *dev, lsm6ds3_vector_t *out) {
    uint8_t status[4], bytes[6];
    HAL_StatusTypeDef st = lsm6ds3_read_regs(dev, 0x3A, status, sizeof(status));
    if (st != HAL_OK) return st;
    unsigned words = status[0] | ((status[1] & 0x0F) << 8);
    if (words < 3 && !(status[1] & 0x20)) return HAL_BUSY;

    // FIFO_PATTERN identifies the next axis even after a partial SPI read.
    unsigned pattern = status[2] | ((status[3] & 3U) << 8);
    for (unsigned i = pattern; i > 0 && i < 3; ++i) {
        st = lsm6ds3_read_regs(dev, 0x3E, bytes, 2);
        if (st != HAL_OK) return st;
    }
    if (pattern) return HAL_BUSY;
    for (unsigned i = 0; i < 6; i += 2) {
        st = lsm6ds3_read_regs(dev, 0x3E, bytes + i, 2);
        if (st != HAL_OK) return st;
    }
    *out = vector(bytes, ACCEL_G_PER_LSB);
    return HAL_OK;
}
