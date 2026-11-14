#include "acquisition.h"
#include <math.h>
#include <string.h>
#include "classifier.h"
#include "config.h"
#include "memory.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

static const char *TAG = "ACQUISITION";
static float s_rr_ring[RR_WINDOW_LENGTH];
static int64_t s_rr_time_ring[RR_WINDOW_LENGTH];
static uint32_t s_rr_total;
static uint32_t s_window_number;
static int s_rr_write;
static int s_rr_count;

#define RR_THRESHOLD 0.100f

/* drain_all=false: normal EINT service (stop once INTB deasserts).
 * drain_all=true : empty the FIFO completely, so the sample counter reflects
 *                  "now" -- used to timestamp RR interrupts in the sample domain. */
static void process_ecg_fifo(bool drain_all)
{
    for (;;) {
        int32_t samples[MAX30003_FIFO_CHUNK_SAMPLES];
        int n = config_read_ecg_fifo(samples, MAX30003_FIFO_CHUNK_SAMPLES);
        if (n < 0) {
            ESP_LOGW(TAG, "FIFO overflow: ECG history contains a gap");
            break;
        }
        if (n > 0) {
            int64_t end_us = esp_timer_get_time();
            int64_t first_us = end_us - (int64_t)(n - 1) * ECG_SAMPLE_PERIOD_US;
            memory_append_ecg_samples(samples, n, first_us);
        }
        if (n == 0) break;
        if (drain_all ? (n < MAX30003_FIFO_CHUNK_SAMPLES)   /* EOF/EMPTY reached */
                      : (gpio_get_level(PIN_MAX_INTB) != 0)) break;
    }
}

static void push_rr(float rr_s)
{
    const int64_t now_us = esp_timer_get_time();
    s_rr_ring[s_rr_write] = rr_s;
    s_rr_time_ring[s_rr_write] = now_us;
    s_rr_write = (s_rr_write + 1) % RR_WINDOW_LENGTH;
    if (s_rr_count < RR_WINDOW_LENGTH) s_rr_count++;
    s_rr_total++;

    if (s_rr_count < RR_WINDOW_LENGTH) return;
    if (s_rr_total != RR_WINDOW_LENGTH && ((s_rr_total - RR_WINDOW_LENGTH) % RR_WINDOW_STRIDE) != 0) return;

    rr_window_t window = {0};
    window.window_number = ++s_window_number;
    window.end_time_us = now_us;
    float sum = 0.0f;
    window.quality_valid = true;
    for (int i = 0; i < RR_WINDOW_LENGTH; ++i) {
        int idx = (s_rr_write + i) % RR_WINDOW_LENGTH; /* oldest to newest */
        float v = s_rr_ring[idx];
        window.rr_s[i] = v;
        sum += v;
        /* User-approved quality gate: intervals at/below 300 ms are invalid. */
        if (!isfinite(v) || v <= RR_THRESHOLD) window.quality_valid = false;
    }
    window.start_time_us = now_us - (int64_t)(sum * 1000000.0f);

    if (!classifier_submit_rr_window(&window)) {
        ESP_LOGW(TAG, "RR window %lu dropped: classifier queue full", (unsigned long)window.window_number);
    } else {
        ESP_LOGD(TAG, "Queued RR window %lu (%d intervals, quality=%s)",
                 (unsigned long)window.window_number, RR_WINDOW_LENGTH,
                 window.quality_valid ? "valid" : "invalid");
    }
}

static void process_rr_interrupt(void)
{
    /* Bring the ECG ring up to date first so the marker index is accurate
     * to within one sample (8 ms) of when the RRINT was serviced. */
    process_ecg_fifo(true);
    float rr_s = config_read_rr_seconds();
    memory_mark_rr_event(rr_s);
    if (!isfinite(rr_s) || rr_s <= 0.0f) {
        ESP_LOGW(TAG, "RTOR invalid/zero (%.4f s)", rr_s);
    }
    
    push_rr(rr_s);
}

void acquisition_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Acquisition task running; ECG FIFO + RTOR producer active");
    for (;;) {
        uint32_t events = 0;
        xTaskNotifyWait(0, UINT32_MAX, &events, portMAX_DELAY);
        /* Drain ECG first to keep FIFO service latency low. All MAX SPI stays here. */
        if (events & ACQ_EVENT_EINT) process_ecg_fifo(false);
        if (events & ACQ_EVENT_RRINT) process_rr_interrupt();
        /* Recheck active-low lines in case another edge occurred while servicing. */
        if (gpio_get_level(PIN_MAX_INTB) == 0) process_ecg_fifo(false);
    }
}