#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "classifier.h"
#include "config.h"

#define ECG_HISTORY_SECONDS 120   /* 60 kB; 300 s overflowed dram0 on the original ESP32 */
#define ECG_HISTORY_SAMPLES (ECG_SAMPLE_RATE_HZ * ECG_HISTORY_SECONDS)

esp_err_t memory_init(void);
void memory_append_ecg_samples(const int32_t *samples, int count, int64_t first_sample_time_us);
void memory_store_af_event(const classification_result_t *result);

/* Map a time range to absolute sample indices [*first, *end) still present in the ring. */
bool memory_get_segment(int64_t start_us, int64_t end_us, uint64_t *first, uint64_t *end);
/* Copy up to max_count samples starting at an absolute sample index; returns count (0 if overwritten). */
int memory_copy_samples(uint64_t first_index, int32_t *dst, int max_count);
/* esp_timer time (us) of an absolute sample index, using the ring's time origin. */
int64_t memory_sample_time_us(uint64_t sample_index);

/* RR-interrupt markers (debug/visualisation). Each RRINT is stamped with the
 * absolute index of the newest ECG sample drained at that moment, so markers
 * line up with the waveform in the sample domain (no esp_timer drift). */
#define RR_MARK_RING 512   /* raw + interpolated markers; ~6.5 kB */
typedef enum {
    RR_MARK_RAW = 0,       /* real MAX30003 RR interrupt */
    RR_MARK_INTERP = 1,    /* synthetic beat created by motion interpolation */
} rr_mark_kind_t;

/* Record a raw RR interrupt at the newest drained sample; returns that sample index. */
uint64_t memory_mark_rr_event(float rr_s);
/* Record an interpolated beat at an explicit absolute sample index. */
void memory_mark_interp_event(uint64_t sample_index, float rr_s);
/* Fill markers of `kind` whose sample index lies in [first, end): offsets are
 * relative to `first`, rr_ms is the interval ending at that beat (0 = invalid).
 * Returns the number written (chronological order). */
int memory_get_rr_marks(uint64_t first, uint64_t end, rr_mark_kind_t kind,
                        uint32_t *offsets, uint16_t *rr_ms, int max_count);