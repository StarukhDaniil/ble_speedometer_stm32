#include "speedometer.h"
#include "ble_app.h"
#include <math.h>

static float vx, vy;

int16_t speedometer_get_speed(void) {
    float cm_per_second = sqrtf(vx * vx + vy * vy) * 100.0f;
    return cm_per_second >= INT16_MAX ? INT16_MAX : (int16_t)(cm_per_second + 0.5f);
}

void speedometer_update(planar_acceleration_t acceleration, float seconds) {
    static uint32_t last_publish_ms;
    vx += acceleration.x * seconds;
    vy += acceleration.y * seconds;
    uint32_t now = HAL_GetTick();
    if (now - last_publish_ms >= 100U) {
        last_publish_ms = now;
        ble_speed_updated();
    }
}
