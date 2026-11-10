#include "acquisition.h"
#include "ble.h"
#include "classifier.h"
#include "config.h"
#include "memory.h"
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

    TaskHandle_t acquisition_handle = NULL;
    BaseType_t ok;
    ok = xTaskCreate(classifier_task, "svm_consumer", 12288, NULL, 5, NULL);
    if (ok != pdPASS) ESP_ERROR_CHECK(ESP_FAIL);
    ok = xTaskCreate(acquisition_task, "max_acquisition", 6144, NULL, 8, &acquisition_handle);
    if (ok != pdPASS || acquisition_handle == NULL) ESP_ERROR_CHECK(ESP_FAIL);

    config_start_interrupts(acquisition_handle);
    config_start_acquisition();
    ESP_LOGI(TAG, "System ready: RR producer -> 60-interval SVM consumer -> BLE notify");
}
