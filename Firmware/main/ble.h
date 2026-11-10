#pragma once
#include <stdint.h>
#include "esp_err.h"

#define RHYTHM_BLE_DEVICE_NAME "Rhythm-ECG"
#define RHYTHM_BLE_SERVICE_UUID_STRING "7b6e0001-6f4b-4a52-9f3d-2a7c5e8b1000"
#define RHYTHM_BLE_CLASSIFICATION_UUID_STRING "7b6e0002-6f4b-4a52-9f3d-2a7c5e8b1000"

esp_err_t ble_init(void);
esp_err_t ble_send_classification(uint8_t result);
