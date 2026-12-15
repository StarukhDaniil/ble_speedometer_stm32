#include "acceleration.h"

enum { CALIBRATION_BLOCKS = 32 };
// One milli-g floor also covers small changes in bias after calibration.
static const float min_threshold_squared = 0.001f * 0.001f;
static float threshold_squared = 0.001f * 0.001f;
// At 6660 Hz each block lasts 9.6 ms. Allow button and startup transients
// to settle before measuring bias, and require sustained evidence to leave rest.
enum { SETTLING_BLOCKS = 24, QUIET_BLOCKS = 20 };
static const float motion_floor_squared = 0.006f * 0.006f;
static unsigned samples, settling, calibration_blocks_left, quiet;
static bool at_rest, pending_motion;
static float pending_x, pending_y;
static float sum_x, sum_y, sum_z;
static lsm6ds3_vector_t calibration_mean;
static float bias_x, bias_y, bias_z, noise_sum_squared;
static bool timing_stationary;
static uint32_t stationary_start_ms, last_block_ms;
static bool speed_reset_at_rest;
static float gravity_z;

static void collect_calibration(float x, float y, float z, unsigned count) {
    if (count == 1) {
        calibration_mean = (lsm6ds3_vector_t){x, y, z};
        noise_sum_squared = 0;
        return;
    }
    float dx = x - calibration_mean.x;
    float dy = y - calibration_mean.y;
    calibration_mean.x += dx / count;
    calibration_mean.y += dy / count;
    calibration_mean.z += (z - calibration_mean.z) / count;
    noise_sum_squared += dx * (x - calibration_mean.x) + dy * (y - calibration_mean.y);
}

static void apply_calibration(unsigned count) {
    bias_x = calibration_mean.x;
    bias_y = calibration_mean.y;
    gravity_z = calibration_mean.z < 0 ? -1.0f : 1.0f;
    bias_z = calibration_mean.z - gravity_z;
    threshold_squared = 9.0f * noise_sum_squared / (count - 1);
    if (threshold_squared < min_threshold_squared) threshold_squared = min_threshold_squared;
}

static void update_stationary_speed_reset(float x, float y, float z, uint32_t now) {
    float dx = x - bias_x, dy = y - bias_y, dz = z - bias_z - gravity_z;
    float residual_squared = dx * dx + dy * dy + dz * dz;
    if (now - last_block_ms > 50U) timing_stationary = false;
    last_block_ms = now;
    if (residual_squared > motion_floor_squared && residual_squared > threshold_squared) {
        timing_stationary = false;
        speed_reset_at_rest = false;
        return;
    }
    if (speed_reset_at_rest) return;
    if (!timing_stationary) {
        stationary_start_ms = now;
        timing_stationary = true;
    }
    if (now - stationary_start_ms >= 1000U) {
        speedometer_reset();
        at_rest = true;
        pending_motion = false;
        quiet = 0;
        speed_reset_at_rest = true;
    }
}

// Independent random-walk estimates with identical tuning on all three axes.
// Normalize covariance by measurement variance R, so R = 1 and Q/R = 0.001.
static lsm6ds3_vector_t estimate;
static float covariance;
static bool filter_initialized;

lsm6ds3_vector_t acceleration_filter(lsm6ds3_vector_t sample) {
    if (!filter_initialized) {
        estimate = sample;
        covariance = 1.0f;
        filter_initialized = true;
        return estimate;
    }

    float predicted_variance = covariance + 0.001f;
    float gain = predicted_variance / (predicted_variance + 1.0f);
    estimate.x += gain * (sample.x - estimate.x);
    estimate.y += gain * (sample.y - estimate.y);
    estimate.z += gain * (sample.z - estimate.z);
    covariance = (1.0f - gain) * predicted_variance;
    return estimate;
}

lsm6ds3_vector_t acceleration_corrected(lsm6ds3_vector_t sample) {
    return (lsm6ds3_vector_t){sample.x - bias_x, sample.y - bias_y, sample.z - bias_z};
}

void acceleration_begin_calibration(void) {
    timing_stationary = false;
    speed_reset_at_rest = false;
    filter_initialized = false;
    samples = 0;
    sum_x = sum_y = sum_z = 0;
    calibration_mean = (lsm6ds3_vector_t){0};
    noise_sum_squared = 0;
    calibration_blocks_left = CALIBRATION_BLOCKS;
    settling = SETTLING_BLOCKS;
    at_rest = true;
    pending_motion = false;
    quiet = 0;
}

bool horizontal_acceleration(lsm6ds3_vector_t sample_g, planar_acceleration_t *out) {
    sum_x += sample_g.x;
    sum_y += sample_g.y;
    sum_z += sample_g.z;
    if (++samples < ACCEL_BLOCK_SAMPLES) return false;

    float x = sum_x / ACCEL_BLOCK_SAMPLES;
    float y = sum_y / ACCEL_BLOCK_SAMPLES;
    float z = sum_z / ACCEL_BLOCK_SAMPLES;
    samples = 0;
    sum_x = sum_y = sum_z = 0;
    if (settling) {
        --settling;
        return false;
    }
    if (calibration_blocks_left) {
        // Estimate the mean and variance of the same block averages used in motion.
        unsigned count = CALIBRATION_BLOCKS - calibration_blocks_left + 1;
        collect_calibration(x, y, z, count);
        if (--calibration_blocks_left == 0) apply_calibration(count);
        return false;
    }

    float dx = x - bias_x;
    float dy = y - bias_y;
    float magnitude_squared = dx * dx + dy * dy;
    update_stationary_speed_reset(x, y, z, HAL_GetTick());
    if (at_rest) {
        if (magnitude_squared <= motion_floor_squared || magnitude_squared <= threshold_squared) {
            pending_motion = false;
            *out = (planar_acceleration_t){0};
            return true;
        }
        if (!pending_motion || dx * pending_x + dy * pending_y <= 0) {
            pending_x = dx;
            pending_y = dy;
            pending_motion = true;
            return false;
        }
        // Include the first block's impulse once the second confirms motion.
        dx += pending_x;
        dy += pending_y;
        pending_motion = false;
        at_rest = false;
    }

    if (magnitude_squared <= threshold_squared) {
        if (speedometer_get_speed() <= 2) {
            if (++quiet >= QUIET_BLOCKS) {
                speedometer_reset();
                at_rest = true;
                quiet = 0;
            }
        } else {
            quiet = 0;
        }
        *out = (planar_acceleration_t){0};
    } else {
        quiet = 0;
        *out = (planar_acceleration_t){dx * 9.80665f, dy * 9.80665f};
    }
    return true;
}
