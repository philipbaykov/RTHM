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

/* RR-interrupt markers (debug/visualisation). Each RRINT is stamped with the
 * absolute index of the newest ECG sample drained at that moment, so markers
 * line up with the waveform in the sample domain (no esp_timer drift). */
#define RR_MARK_RING 512   /* ~5 min of beats at 100 bpm; 6 kB */
void memory_mark_rr_event(float rr_s);
/* Fill markers whose sample index lies in [first, end): offsets are relative to
 * `first`, rr_ms is the RTOR value reported with that interrupt (0 = invalid).
 * Returns the number written (chronological order). */
int memory_get_rr_marks(uint64_t first, uint64_t end,
                        uint32_t *offsets, uint16_t *rr_ms, int max_count);