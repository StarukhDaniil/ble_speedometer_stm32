#pragma once

#include "lsm6ds3.h"
#include "speedometer.h"

static inline planar_acceleration_t horizontal_acceleration(lsm6ds3_vector_t sample_g) {
    return (planar_acceleration_t){sample_g.x * 9.80665f, sample_g.y * 9.80665f};
}
