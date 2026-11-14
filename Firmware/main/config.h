#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_SPI_MOSI 11  
#define PIN_SPI_MISO 13
#define PIN_SPI_SCLK 12
#define PIN_SPI_CS   10
#define PIN_MAX_INTB 9
#define PIN_MAX_INT2B 46

#define ECG_SAMPLE_RATE_HZ 125
#define ECG_SAMPLE_PERIOD_US (1000000 / ECG_SAMPLE_RATE_HZ)
#define MAX30003_RTOR_LSB_S 0.008f
#define MAX30003_FIFO_CHUNK_SAMPLES 16

enum {
    ACQ_EVENT_EINT = 1u << 0,
    ACQ_EVENT_RRINT = 1u << 1,
};

esp_err_t config_init(void);
void config_start_interrupts(TaskHandle_t acquisition_task);
void config_start_acquisition(void);
int config_read_ecg_fifo(int32_t *out, int capacity); /* -1 = FIFO overflow */
float config_read_rr_seconds(void);
