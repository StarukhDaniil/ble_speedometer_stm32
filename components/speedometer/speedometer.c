#include "speedometer.h"
#include <math.h>

static float vx, vy;

int16_t speedometer_get_speed(void) {
    float cm_per_second = sqrtf(vx * vx + vy * vy) * 100.0f;
    return cm_per_second >= INT16_MAX ? INT16_MAX : (int16_t)(cm_per_second + 0.5f);
}

void speedometer_reset(void) {
    vx = 0;
    vy = 0;
}

void speedometer_update(planar_acceleration_t acceleration, float seconds) {
    vx += acceleration.x * seconds;
    vy += acceleration.y * seconds;
}
