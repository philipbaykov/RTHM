#include "memory.h"
#include <math.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "ECG_MEMORY";
/* Raw ECG ring (ECG_HISTORY_SECONDS). Timestamps are derived from sample index. */
static int32_t s_ecg_history[ECG_HISTORY_SAMPLES];
static uint32_t s_write_index;
static uint32_t s_valid_count;
static uint64_t s_total_samples;
static int64_t s_time_origin_us;
static bool s_origin_valid;
static SemaphoreHandle_t s_history_mutex;

/* RR-interrupt marker ring (guarded by s_history_mutex). */
static uint64_t s_rr_mark_idx[RR_MARK_RING];
static uint16_t s_rr_mark_ms[RR_MARK_RING];
static uint8_t s_rr_mark_kind[RR_MARK_RING];
static uint32_t s_rr_mark_total;

esp_err_t memory_init(void)
{
    s_history_mutex = xSemaphoreCreateMutex();
    if (!s_history_mutex) return ESP_ERR_NO_MEM;
    ESP_LOGI(TAG, "ECG ring ready: %d samples (%d s at %d Hz)",
             ECG_HISTORY_SAMPLES, ECG_HISTORY_SECONDS, ECG_SAMPLE_RATE_HZ);
    return ESP_OK;
}

void memory_append_ecg_samples(const int32_t *samples, int count, int64_t first_sample_time_us)
{
    if (!samples || count <= 0 || !s_history_mutex) return;
    xSemaphoreTake(s_history_mutex, portMAX_DELAY);
    if (!s_origin_valid) {
        s_time_origin_us = first_sample_time_us - (int64_t)s_total_samples * ECG_SAMPLE_PERIOD_US;
        s_origin_valid = true;
    }
    for (int i = 0; i < count; ++i) {
        s_ecg_history[s_write_index] = samples[i];
        s_write_index = (s_write_index + 1) % ECG_HISTORY_SAMPLES;
        if (s_valid_count < ECG_HISTORY_SAMPLES) s_valid_count++;
        s_total_samples++;
    }
    xSemaphoreGive(s_history_mutex);
}

void memory_store_af_event(const classification_result_t *result)
{
    if (!result || !s_history_mutex) return;
    uint64_t first_sample = 0, end_sample = 0;
    uint32_t available = 0;
    bool history_ready = false;
    xSemaphoreTake(s_history_mutex, portMAX_DELAY);
    if (s_origin_valid && s_valid_count) {
        int64_t first_t = result->start_time_us - s_time_origin_us;
        int64_t end_t = result->end_time_us - s_time_origin_us;
        if (end_t >= 0) {
            first_sample = first_t > 0 ? (uint64_t)(first_t / ECG_SAMPLE_PERIOD_US) : 0;
            end_sample = (uint64_t)(end_t / ECG_SAMPLE_PERIOD_US) + 1;
            uint64_t oldest = s_total_samples - s_valid_count;
            if (first_sample < oldest) first_sample = oldest;
            if (end_sample > s_total_samples) end_sample = s_total_samples;
            if (end_sample > first_sample) available = (uint32_t)(end_sample - first_sample);
            history_ready = true;
        }
    }
    xSemaphoreGive(s_history_mutex);

    ESP_LOGI(TAG, "AF event %lu: ECG segment indices [%llu,%llu), %lu samples; storage backend TODO",
             (unsigned long)result->window_number,
             (unsigned long long)first_sample, (unsigned long long)end_sample,
             (unsigned long)available);
    if (!history_ready || available == 0) {
        ESP_LOGW(TAG, "Requested ECG segment is not present in the 300 s ring (startup/overwritten history)");
    }
    /* TODO: copy the indicated ring range in chronological order and write it to
       the selected external flash/SD backend after the storage part is selected. */
}

bool memory_get_segment(int64_t start_us, int64_t end_us, uint64_t *first, uint64_t *end)
{
    bool ok = false;
    if (!first || !end || !s_history_mutex) return false;
    xSemaphoreTake(s_history_mutex, portMAX_DELAY);
    if (s_origin_valid && s_valid_count) {
        int64_t first_t = start_us - s_time_origin_us;
        int64_t end_t   = end_us   - s_time_origin_us;
        if (end_t >= 0) {
            uint64_t f = first_t > 0 ? (uint64_t)(first_t / ECG_SAMPLE_PERIOD_US) : 0;
            uint64_t e = (uint64_t)(end_t / ECG_SAMPLE_PERIOD_US) + 1;
            uint64_t oldest = s_total_samples - s_valid_count;
            if (f < oldest) f = oldest;
            if (e > s_total_samples) e = s_total_samples;
            if (e > f) { *first = f; *end = e; ok = true; }
        }
    }
    xSemaphoreGive(s_history_mutex);
    return ok;
}

int memory_copy_samples(uint64_t first_index, int32_t *dst, int max_count)
{
    int n = 0;
    if (!dst || max_count <= 0 || !s_history_mutex) return 0;
    xSemaphoreTake(s_history_mutex, portMAX_DELAY);
    uint64_t oldest = s_total_samples - s_valid_count;
    if (first_index >= oldest && first_index < s_total_samples) {
        uint64_t avail = s_total_samples - first_index;
        n = avail < (uint64_t)max_count ? (int)avail : max_count;
        for (int i = 0; i < n; ++i)
            dst[i] = s_ecg_history[(first_index + i) % ECG_HISTORY_SAMPLES];
    }
    xSemaphoreGive(s_history_mutex);
    return n;
}

int64_t memory_sample_time_us(uint64_t sample_index)
{
    int64_t t = 0;
    if (!s_history_mutex) return 0;
    xSemaphoreTake(s_history_mutex, portMAX_DELAY);
    t = s_time_origin_us + (int64_t)sample_index * ECG_SAMPLE_PERIOD_US;
    xSemaphoreGive(s_history_mutex);
    return t;
}

static uint16_t rr_to_ms(float rr_s)
{
    if (!isfinite(rr_s) || rr_s <= 0.0f) return 0;
    float v = rr_s * 1000.0f + 0.5f;
    return v > 65535.0f ? 65535 : (uint16_t)v;
}

/* Caller must hold s_history_mutex. */
static void mark_locked(uint64_t idx, uint16_t ms, rr_mark_kind_t kind)
{
    uint32_t slot = s_rr_mark_total % RR_MARK_RING;
    s_rr_mark_idx[slot] = idx;
    s_rr_mark_ms[slot] = ms;
    s_rr_mark_kind[slot] = (uint8_t)kind;
    s_rr_mark_total++;
}

uint64_t memory_mark_rr_event(float rr_s)
{
    if (!s_history_mutex) return 0;
    uint16_t ms = rr_to_ms(rr_s);
    xSemaphoreTake(s_history_mutex, portMAX_DELAY);
    /* Newest sample that has been drained = the sample "at" the interrupt. */
    uint64_t idx = s_total_samples ? s_total_samples - 1 : 0;
    mark_locked(idx, ms, RR_MARK_RAW);
    xSemaphoreGive(s_history_mutex);
    return idx;
}

void memory_mark_interp_event(uint64_t sample_index, float rr_s)
{
    if (!s_history_mutex) return;
    uint16_t ms = rr_to_ms(rr_s);
    xSemaphoreTake(s_history_mutex, portMAX_DELAY);
    mark_locked(sample_index, ms, RR_MARK_INTERP);
    xSemaphoreGive(s_history_mutex);
}

int memory_get_rr_marks(uint64_t first, uint64_t end, rr_mark_kind_t kind,
                        uint32_t *offsets, uint16_t *rr_ms, int max_count)
{
    int n = 0;
    if (!offsets || !rr_ms || max_count <= 0 || !s_history_mutex) return 0;
    xSemaphoreTake(s_history_mutex, portMAX_DELAY);
    uint32_t stored = s_rr_mark_total < RR_MARK_RING ? s_rr_mark_total : RR_MARK_RING;
    for (uint32_t k = s_rr_mark_total - stored; k != s_rr_mark_total && n < max_count; ++k) {
        uint32_t slot = k % RR_MARK_RING;
        if (s_rr_mark_kind[slot] != (uint8_t)kind) continue;
        uint64_t idx = s_rr_mark_idx[slot];
        if (idx >= first && idx < end) {
            offsets[n] = (uint32_t)(idx - first);
            rr_ms[n] = s_rr_mark_ms[slot];
            n++;
        }
    }
    xSemaphoreGive(s_history_mutex);
    return n;
}
