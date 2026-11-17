#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Use this for ESP32-S3 
/*
#define PIN_SPI_MOSI 11  
#define PIN_SPI_MISO 13
#define PIN_SPI_SCLK 12
#define PIN_SPI_CS   10
#define PIN_MAX_INTB 9
#define PIN_MAX_INT2B 46
*/

//Use this for Feather ESP32 (temp)
#define PIN_SPI_MOSI  18
#define PIN_SPI_MISO  19
#define PIN_SPI_SCLK  5
#define PIN_SPI_CS    4
#define PIN_MAX_INTB  36   // add external 10k pull-up to 3V3
#define PIN_MAX_INT2B 33  

#define PIN_I2C_SDA   23
#define PIN_I2C_SCL   22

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