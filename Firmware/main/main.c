#include "acquisition.h"
#include "ble.h"
#include "classifier.h"
#include "config.h"
#include "memory.h"
#include "motion.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "RHYTHM_MAIN";

void app_main(void)
{
    ESP_LOGI(TAG, "Rhythm-ECG firmware starting");
    ESP_ERROR_CHECK(config_init());
    ESP_ERROR_CHECK(memory_init());
    ESP_ERROR_CHECK(classifier_init());
    ESP_ERROR_CHECK(ble_init());
    /* Non-fatal: without the MPU-6050 there is no motion shading or interpolation. */
    if (motion_init() != ESP_OK) ESP_LOGW(TAG, "MPU-6050 unavailable; motion detection disabled");

    TaskHandle_t acquisition_handle = NULL;
    BaseType_t ok;
    ok = xTaskCreate(classifier_task, "svm_consumer", 12288, NULL, 5, NULL);
    if (ok != pdPASS) ESP_ERROR_CHECK(ESP_FAIL);
    /* Above the classifier (5) so sampling continues during serial streaming,
       below acquisition (8) so it never delays MAX30003 FIFO service. */
    ok = xTaskCreate(motion_task, "mpu6050", 3072, NULL, 6, NULL);
    if (ok != pdPASS) ESP_ERROR_CHECK(ESP_FAIL);
    ok = xTaskCreate(acquisition_task, "max_acquisition", 6144, NULL, 8, &acquisition_handle);
    if (ok != pdPASS || acquisition_handle == NULL) ESP_ERROR_CHECK(ESP_FAIL);

    config_start_interrupts(acquisition_handle);
    config_start_acquisition();
    ESP_LOGI(TAG, "System ready: RR producer -> 60-interval SVM consumer -> BLE notify");
}
