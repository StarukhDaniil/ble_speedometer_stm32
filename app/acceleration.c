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

lsm6ds3_vector_t acceleration_corrected(lsm6ds3_vector_t sample) {
    return (lsm6ds3_vector_t){sample.x - bias_x, sample.y - bias_y, sample.z - bias_z};
}

void acceleration_begin_calibration(void) {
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
        float dx = x - calibration_mean.x;
        float dy = y - calibration_mean.y;
        calibration_mean.x += dx / count;
        calibration_mean.y += dy / count;
        calibration_mean.z += (z - calibration_mean.z) / count;
        noise_sum_squared += dx * (x - calibration_mean.x) + dy * (y - calibration_mean.y);
        if (--calibration_blocks_left == 0) {
            bias_x = calibration_mean.x;
            bias_y = calibration_mean.y;
            // A level device measures +1 g or -1 g depending on which face is up.
            bias_z = calibration_mean.z - (calibration_mean.z < 0 ? -1.0f : 1.0f);
            threshold_squared = 9.0f * noise_sum_squared / (CALIBRATION_BLOCKS - 1);
            if (threshold_squared < min_threshold_squared)
                threshold_squared = min_threshold_squared;
        }
        return false;
    }

    float dx = x - bias_x;
    float dy = y - bias_y;
    float magnitude_squared = dx * dx + dy * dy;
    if (at_rest) {
        if (magnitude_squared <= motion_floor_squared || magnitude_squared <= threshold_squared) {
            // Track slow changes in the stationary offset (about a 1.2 s time constant).
            bias_x += dx / 128.0f;
            bias_y += dy / 128.0f;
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
