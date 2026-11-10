#pragma once
#include <stdint.h>
#include "esp_err.h"
#include "classifier.h"
#include "config.h"

#define ECG_HISTORY_SECONDS 300
#define ECG_HISTORY_SAMPLES (ECG_SAMPLE_RATE_HZ * ECG_HISTORY_SECONDS)

esp_err_t memory_init(void);
void memory_append_ecg_samples(const int32_t *samples, int count, int64_t first_sample_time_us);
void memory_store_af_event(const classification_result_t *result);
