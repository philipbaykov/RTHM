#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "classifier.h"
#include "config.h"

#define ECG_HISTORY_SECONDS 300
#define ECG_HISTORY_SAMPLES (ECG_SAMPLE_RATE_HZ * ECG_HISTORY_SECONDS)

esp_err_t memory_init(void);
void memory_append_ecg_samples(const int32_t *samples, int count, int64_t first_sample_time_us);
void memory_store_af_event(const classification_result_t *result);

/* Map a time range to absolute sample indices [*first, *end) still present in the ring. */
bool memory_get_segment(int64_t start_us, int64_t end_us, uint64_t *first, uint64_t *end);
/* Copy up to max_count samples starting at an absolute sample index; returns count (0 if overwritten). */
int memory_copy_samples(uint64_t first_index, int32_t *dst, int max_count);
