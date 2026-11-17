#include "acquisition.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "classifier.h"
#include "config.h"
#include "memory.h"
#include "motion.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

static const char *TAG = "ACQUISITION";

/* RR window ring (cleaned stream: real + interpolated intervals). */
static float s_rr_ring[RR_WINDOW_LENGTH];
static bool s_rr_interp_ring[RR_WINDOW_LENGTH];
static uint32_t s_window_number;
static int s_rr_write;
static int s_rr_count;
static int s_since_emit;          /* intervals pushed since the last emitted window */

/* Motion-interpolation state. A "clean" beat is one whose RR interval does
 * not overlap any motion-active second. Corrupted beats are held back until
 * the next clean beat, then the whole gap is replaced by interpolation. */
static bool s_have_anchor;        /* a clean beat exists to interpolate from */
static float s_anchor_rr_s;       /* RR of the last clean beat */
static uint64_t s_anchor_idx;     /* sample index of the last clean beat */
static int s_pending_n;           /* corrupted beats held since the anchor */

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

static void rr_history_reset(const char *why)
{
    ESP_LOGW(TAG, "RR history restarted: %s", why);
    s_rr_count = 0;
    s_rr_write = 0;
    s_since_emit = 0;
    s_have_anchor = false;
    s_pending_n = 0;
}

/* Append one interval to the window ring (no window is emitted here). */
static void ring_push(float rr_s, bool interpolated)
{
    s_rr_ring[s_rr_write] = rr_s;
    s_rr_interp_ring[s_rr_write] = interpolated;
    s_rr_write = (s_rr_write + 1) % RR_WINDOW_LENGTH;
    if (s_rr_count < RR_WINDOW_LENGTH) s_rr_count++;
    s_since_emit++;
}

/* Emit a window if the ring is full and STRIDE intervals have arrived.
 * Only called after a real (clean) beat, so a window always ends on real data
 * and end_time_us = now is exact. */
static void maybe_emit_window(int64_t now_us)
{
    if (s_rr_count < RR_WINDOW_LENGTH || s_since_emit < RR_WINDOW_STRIDE) return;
    s_since_emit = 0;

    rr_window_t window = {0};
    window.window_number = ++s_window_number;
    window.end_time_us = now_us;
    window.quality_valid = true;
    float sum = 0.0f;
    for (int i = 0; i < RR_WINDOW_LENGTH; ++i) {
        int idx = (s_rr_write + i) % RR_WINDOW_LENGTH; /* oldest to newest */
        float v = s_rr_ring[idx];
        window.rr_s[i] = v;
        sum += v;
        if (s_rr_interp_ring[idx]) {
            window.interp_mask |= (1ULL << i);
            window.interp_count++;
        }
        /* Quality gate: intervals at/below RR_THRESHOLD are invalid. */
        if (!isfinite(v) || v <= RR_THRESHOLD) window.quality_valid = false;
    }
    window.start_time_us = now_us - (int64_t)(sum * 1000000.0f);

    if (!classifier_submit_rr_window(&window)) {
        ESP_LOGW(TAG, "RR window %lu dropped: classifier queue full", (unsigned long)window.window_number);
    } else {
        ESP_LOGD(TAG, "Queued RR window %lu (%u interpolated, quality=%s)",
                 (unsigned long)window.window_number, (unsigned)window.interp_count,
                 window.quality_valid ? "valid" : "invalid");
    }
}

/* Replace the corrupted span between the anchor beat and the start of the
 * current clean interval with linearly interpolated RR intervals.
 *   gap duration D = time from the anchor beat to the start of this interval,
 *                    measured in ECG samples (robust to false/missed/invalid
 *                    RTOR values inside the artifact);
 *   k              = number of beats that fit, from the mean neighbouring RR;
 *   values         = linear ramp anchor_rr -> rr_after, scaled to sum to D,
 *                    so the timeline stays exact.
 * Returns false (and restarts history) if the gap can't be interpolated. */
static bool interpolate_gap(float rr_after_s, uint64_t idx_now)
{
    const float fs = (float)ECG_SAMPLE_RATE_HZ;
    int64_t gap_samples = (int64_t)(idx_now - s_anchor_idx) - (int64_t)lroundf(rr_after_s * fs);
    float gap_s = (float)gap_samples / fs;

    if (gap_s <= 0.0f) {                 /* nothing measurable to fill */
        return true;
    }
    if (gap_s > RR_INTERP_MAX_GAP_S) {
        char why[64];
        snprintf(why, sizeof(why), "motion gap %.1f s > %.1f s", gap_s, RR_INTERP_MAX_GAP_S);
        rr_history_reset(why);
        return false;
    }

    const float rr_before = s_anchor_rr_s;
    const float mean_rr = 0.5f * (rr_before + rr_after_s);
    int k = (int)lroundf(gap_s / mean_rr);
    if (k < 1) k = 1;
    if (k > RR_WINDOW_LENGTH) k = RR_WINDOW_LENGTH;

    float r[RR_WINDOW_LENGTH];
    float sum = 0.0f;
    for (int j = 1; j <= k; ++j) {
        r[j - 1] = rr_before + (rr_after_s - rr_before) * (float)j / (float)(k + 1);
        sum += r[j - 1];
    }
    const float scale = gap_s / sum;     /* keep sum(interp) == gap duration */

    double cum_s = 0.0;
    for (int j = 0; j < k; ++j) {
        float v = r[j] * scale;
        cum_s += v;
        ring_push(v, true);
        memory_mark_interp_event(s_anchor_idx + (uint64_t)llround(cum_s * fs), v);
    }
    ESP_LOGI(TAG, "Motion: replaced %d raw beat(s) / %.2f s with %d interpolated RR (%.3f -> %.3f s)",
             s_pending_n, gap_s, k, rr_before, rr_after_s);
    return true;
}

static void process_rr_interrupt(void)
{
    /* Bring the ECG ring up to date first so the marker index is accurate
     * to within one sample (8 ms) of when the RRINT was serviced. */
    process_ecg_fifo(true);
    float rr_s = config_read_rr_seconds();
    const int64_t now_us = esp_timer_get_time();
    const uint64_t idx_now = memory_mark_rr_event(rr_s);   /* raw marker (red) */
    const bool rr_valid = isfinite(rr_s) && rr_s > 0.0f;
    if (!rr_valid) ESP_LOGW(TAG, "RTOR invalid/zero (%.4f s)", rr_s);

    /* Is this beat's interval [now - rr, now] overlapping motion? */
    const int64_t span_us = rr_valid ? (int64_t)(rr_s * 1e6f) : 0;
    if (motion_is_active(now_us - span_us, now_us)) {
        if (s_have_anchor) s_pending_n++;   /* hold back; fill in when motion ends */
        /* No anchor (startup / just restarted): nothing to interpolate from, drop. */
        return;
    }

    /* Clean beat. Close any pending corrupted span first. */
    if (s_pending_n > 0) {
        if (rr_valid) interpolate_gap(rr_s, idx_now);   /* resets history itself if gap too long */
        else rr_history_reset("invalid RR right after motion");
        s_pending_n = 0;
    }

    ring_push(rr_s, false);
    if (rr_valid) {
        s_have_anchor = true;
        s_anchor_rr_s = rr_s;
        s_anchor_idx = idx_now;
    }
    maybe_emit_window(now_us);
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