#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define RHYTHM_BLE_DEVICE_NAME "Rhythm-ECG"
#define RHYTHM_BLE_SERVICE_UUID_STRING "7b6e0001-6f4b-4a52-9f3d-2a7c5e8b1000"
#define RHYTHM_BLE_CLASSIFICATION_UUID_STRING "7b6e0002-6f4b-4a52-9f3d-2a7c5e8b1000"
#define RHYTHM_BLE_SEGMENT_UUID_STRING "7b6e0003-6f4b-4a52-9f3d-2a7c5e8b1000"  /* notify; see seg_ble.h */

esp_err_t ble_init(void);
esp_err_t ble_send_classification(uint8_t result);

/* ECG segment characteristic (used by seg_ble.c). */
bool ble_segment_ready(void);              /* connected and phone subscribed to segment notifications */
uint16_t ble_segment_max_payload(void);    /* ATT MTU - 3 for the current link (20 until MTU exchange) */
/* ESP_OK, ESP_ERR_NO_MEM (stack buffers full: wait and retry),
 * ESP_ERR_INVALID_STATE (link gone / unsubscribed), ESP_FAIL (other). */
esp_err_t ble_segment_notify(const void *data, uint16_t len);
