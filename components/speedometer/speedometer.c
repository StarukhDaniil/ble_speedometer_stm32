#include "speedometer.h"
#include "stm32wbxx_hal.h"

#include "stdlib.h"
#include "ble_app.h"

static int16_t curr_speed = 0;

int16_t speedometer_get_speed(void) {
    return curr_speed;
}

void speedometer_update(void) {
    curr_speed = rand() % 100;
    
    ble_speed_updated();
}