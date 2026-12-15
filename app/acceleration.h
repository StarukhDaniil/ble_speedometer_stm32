#pragma once

#include <stdbool.h>
#include "lsm6ds3.h"
#include "speedometer.h"

enum { ACCEL_BLOCK_SAMPLES = 64 };

void acceleration_begin_calibration(void);
lsm6ds3_vector_t acceleration_filter(lsm6ds3_vector_t sample);
lsm6ds3_vector_t acceleration_corrected(lsm6ds3_vector_t sample);
// Emits one average per complete block after calibration, or immediately in uncalibrated mode once a block is full.
bool horizontal_acceleration(lsm6ds3_vector_t sample_g, planar_acceleration_t *out);
