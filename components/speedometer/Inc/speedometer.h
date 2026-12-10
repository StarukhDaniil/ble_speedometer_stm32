#pragma once
#include <stdint.h>

typedef struct { float x, y; } planar_acceleration_t; // m/s²
int16_t speedometer_get_speed(void); // cm/s
void speedometer_reset(void);
void speedometer_update(planar_acceleration_t acceleration, float seconds);
