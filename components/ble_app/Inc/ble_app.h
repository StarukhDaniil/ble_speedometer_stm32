#pragma once
#include <stdint.h>

// Each axis is a signed little-endian int16 in mg (1 g = 1000 mg).
enum { BLE_VALUE_BYTES = 2 };

void ble_acceleration_sample(float x_g, float y_g, float z_g);
void ble_acceleration_process(void);
void ble_measurement_payload(unsigned characteristic, uint8_t payload[BLE_VALUE_BYTES]);
