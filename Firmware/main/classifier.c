#include "classifier.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ble.h"
#include "config.h"
#include "seg_ble.h"
#include "memory.h"
#include "motion.h"
#include "svm_model.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "AF_CLASSIFIER";
static QueueHandle_t s_window_queue;

static float sample_std(const float *x, int n, float mean)
{
    if (n < 2) return NAN;
    double sum = 0.0;
    for (int i = 0; i < n; ++i) {
        double d = (double)x[i] - mean;
        sum += d * d;
    }
    return (float)sqrt(sum / (double)(n - 1));
}

/* Match the Python training implementation: Chebyshev distance, m=2,
 * r=0.2*sample_std, count only non-self template pairs. */
static float sample_entropy(const float *rr, int n, float sd)
{
    const int m = 2;
    float tolerance = 0.2f * sd;
    if (n <= m + 1 || !isfinite(tolerance) || tolerance <= 0.0f) return NAN;
    int matches_m = 0;
    int matches_m1 = 0;
    /* m=2 templates: n-m+1 templates, so i < n-m+1. */
    for (int i = 0; i < n - m + 1; ++i) {
        for (int j = i + 1; j < n - m + 1; ++j) {
            float d0 = fabsf(rr[i] - rr[j]);
            float d1 = fabsf(rr[i + 1] - rr[j + 1]);
            if (d0 <= tolerance && d1 <= tolerance) matches_m++;
        }
    }
    /* m+1=3 templates: n-(m+1)+1 = n-m templates. */
    for (int i = 0; i < n - m; ++i) {
        for (int j = i + 1; j < n - m; ++j) {
            float d0 = fabsf(rr[i] - rr[j]);
            float d1 = fabsf(rr[i + 1] - rr[j + 1]);
            float d2 = fabsf(rr[i + 2] - rr[j + 2]);
            if (d0 <= tolerance && d1 <= tolerance && d2 <= tolerance) matches_m1++;
        }
    }
    if (matches_m == 0) return NAN;
    if (matches_m1 == 0) return INFINITY;
    return -logf((float)matches_m1 / (float)matches_m);
}

static void compute_features(const float *rr, float out[5])
{
    double sum = 0.0;
    for (int i = 0; i < RR_WINDOW_LENGTH; ++i) sum += rr[i];
    float mean = (float)(sum / RR_WINDOW_LENGTH);
    float diff_sq_sum = 0.0f;
    float abs_diff_sum = 0.0f;
    int nn50 = 0;
    for (int i = 0; i < RR_WINDOW_LENGTH - 1; ++i) {
        float d = rr[i + 1] - rr[i];
        diff_sq_sum += d * d;
        abs_diff_sum += fabsf(d);
        if (fabsf(d) > 0.050f) nn50++;
    }
    (void)abs_diff_sum;
    float sd = sample_std(rr, RR_WINDOW_LENGTH, mean);
    out[0] = (sqrtf(diff_sq_sum / (RR_WINDOW_LENGTH - 1)) / mean);
    out[1] = sd / mean;

    /* numpy.histogram(normalized_rr, bins=16, range=(0.4,1.6)); normalized
       RR is clipped to [0.4, 1.6-1e-9], so every sample lands in a bin. */
    uint8_t counts[16] = {0};
    for (int i = 0; i < RR_WINDOW_LENGTH; ++i) {
        float v = rr[i] / mean;
        if (v < 0.4f) v = 0.4f;
        if (v >= 1.6f) v = 1.6f - 1.0e-7f;
        int bin = (int)((v - 0.4f) / 0.075f);
        if (bin < 0) bin = 0;
        if (bin > 15) bin = 15;
        counts[bin]++;
    }
    float entropy = 0.0f;
    for (int i = 0; i < 16; ++i) {
        if (counts[i]) {
            float p = (float)counts[i] / RR_WINDOW_LENGTH;
            entropy -= p * (logf(p) / logf(2.0f));
        }
    }
    out[2] = entropy / 4.0f; /* log2(16) */
    out[3] = sample_entropy(rr, RR_WINDOW_LENGTH, sd);
    out[4] = (float)nn50 / (RR_WINDOW_LENGTH - 1);
}

static float svm_decision(const float raw_features[5])
{
    float scaled[5];
    for (int j = 0; j < 5; ++j) {
        float v = raw_features[j];
        if (!isfinite(v)) v = svm_imputer_medians[j];
        scaled[j] = (v - svm_scaler_mean[j]) / svm_scaler_scale[j];
    }

    double score = SVM_INTERCEPT;
    for (int i = 0; i < SVM_N_SUPPORT_VECTORS; ++i) {
        float dist2 = 0.0f;
        for (int j = 0; j < 5; ++j) {
            float d = scaled[j] - svm_support_vectors[i][j];
            dist2 += d * d;
        }
        score += (double)svm_dual_coef[i] * expf(-SVM_GAMMA * dist2);
    }
    return (float)score;
}

esp_err_t classifier_init(void)
{
    s_window_queue = xQueueCreate(4, sizeof(rr_window_t));
    if (!s_window_queue) return ESP_ERR_NO_MEM;
    ESP_LOGI(TAG, "SVM loaded: %d support vectors, threshold=%.8f, window=%d RR, stride=%d",
             SVM_N_SUPPORT_VECTORS, SVM_THRESHOLD, RR_WINDOW_LENGTH, RR_WINDOW_STRIDE);
    return ESP_OK;
}

bool classifier_submit_rr_window(const rr_window_t *window)
{
    if (!s_window_queue || !window) return false;
    return xQueueSend(s_window_queue, window, 0) == pdTRUE;
}

#if !SEGMENT_OUTPUT_BLE
#define SERIAL_CHUNK 125   /* samples per line (1 s of ECG at 125 Hz) */
#define RR_MARK_CHUNK 32   /* marker pairs per #RR line */
#define RR_MARK_MAX 256    /* max markers per window (60 RR -> ~61 expected) */

/* Stream the raw ECG behind one classified window over the console UART.
 *   #WIN,<win>,<code>,<svm_score>,<fs_hz>,<n_samples>
 *   #ECG,<win>,<n_in_line>,<raw>,<raw>,...        (repeated)
 *   #RR,<win>,<n_in_line>,<offset>,<rr_ms>,...    (0+ lines; raw RR interrupts;
 *                                                  offset = sample index in window)
 *   #RRI,<win>,<n_in_line>,<offset>,<rr_ms>,...   (0+ lines; interpolated beats)
 *   #MOT,<win>,<n_spans>,<start>,<end>,...         (0-1 line; sample offsets [start,end) where
 *                                                  the accelerometer was over threshold)
 *   #END,<win>
 * Each line is built in a buffer and written with one fputs(). The history
 * mutex is only held inside memory_copy_samples(), never during serial output. */
static void stream_marks(char *line, size_t line_size, uint32_t win, const char *tag,
                         uint64_t first, uint64_t end, rr_mark_kind_t kind)
{
    static uint32_t mark_off[RR_MARK_MAX];
    static uint16_t mark_ms[RR_MARK_MAX];
    int nm = memory_get_rr_marks(first, end, kind, mark_off, mark_ms, RR_MARK_MAX);
    for (int k = 0; k < nm; k += RR_MARK_CHUNK) {
        int cnt = (nm - k) < RR_MARK_CHUNK ? (nm - k) : RR_MARK_CHUNK;
        int len = snprintf(line, line_size, "%s,%lu,%d", tag, (unsigned long)win, cnt);
        for (int i = 0; i < cnt; ++i)
            len += snprintf(line + len, line_size - len, ",%lu,%u",
                            (unsigned long)mark_off[k + i], (unsigned)mark_ms[k + i]);
        line[len++] = '\n';
        line[len] = 0;
        fputs(line, stdout);
    }
}

#define MOTION_SPANS_MAX 16

/* Motion-active spans (whole seconds, see motion.h) inside this ECG segment. */
static void stream_motion(char *line, size_t line_size, uint32_t win, uint64_t first, uint64_t end)
{
    int64_t t0 = memory_sample_time_us(first);
    int64_t t1 = memory_sample_time_us(end);
    int64_t a[MOTION_SPANS_MAX], b[MOTION_SPANS_MAX];
    int n = motion_get_active_spans(t0, t1, a, b, MOTION_SPANS_MAX);
    if (n <= 0) return;
    const int64_t max_off = (int64_t)(end - first);
    int len = snprintf(line, line_size, "#MOT,%lu,%d", (unsigned long)win, n);
    for (int i = 0; i < n; ++i) {
        int64_t s0 = (a[i] - t0) / ECG_SAMPLE_PERIOD_US;
        int64_t s1 = (b[i] - t0 + ECG_SAMPLE_PERIOD_US - 1) / ECG_SAMPLE_PERIOD_US;
        if (s0 < 0) s0 = 0;
        if (s1 > max_off) s1 = max_off;
        len += snprintf(line + len, line_size - len, ",%ld,%ld", (long)s0, (long)s1);
    }
    line[len++] = '\n';
    line[len] = 0;
    fputs(line, stdout);
}

static void stream_window_serial(const classification_result_t *r)
{
    static int32_t buf[SERIAL_CHUNK];
    static char line[SERIAL_CHUNK * 9 + 48];   /* <= 8 chars/sample incl. comma */
    uint64_t first, end;

    if (!memory_get_segment(r->start_time_us, r->end_time_us, &first, &end)) {
        printf("#WIN,%lu,%u,%.6f,%d,0\n#END,%lu\n", (unsigned long)r->window_number,
               (unsigned)r->code, r->decision_score, ECG_SAMPLE_RATE_HZ,
               (unsigned long)r->window_number);
        fflush(stdout);
        return;
    }
    printf("#WIN,%lu,%u,%.6f,%d,%lu\n", (unsigned long)r->window_number,
           (unsigned)r->code, r->decision_score, ECG_SAMPLE_RATE_HZ,
           (unsigned long)(end - first));

    for (uint64_t pos = first; pos < end; ) {
        int want = (end - pos) < SERIAL_CHUNK ? (int)(end - pos) : SERIAL_CHUNK;
        int n = memory_copy_samples(pos, buf, want);
        if (n <= 0) break;   /* overwritten mid-stream; host sees a short count and drops the window */
        int len = snprintf(line, sizeof(line), "#ECG,%lu,%d",
                           (unsigned long)r->window_number, n);
        for (int i = 0; i < n; ++i)
            len += snprintf(line + len, sizeof(line) - len, ",%ld", (long)buf[i]);
        line[len++] = '\n';
        line[len] = 0;
        fputs(line, stdout);
        pos += n;
        vTaskDelay(1);       /* yield so IDLE/WDT are never starved by console output */
    }

    /* Raw RR interrupts (red) and interpolated beats (green) inside this segment. */
    stream_marks(line, sizeof(line), r->window_number, "#RR", first, end, RR_MARK_RAW);
    stream_marks(line, sizeof(line), r->window_number, "#RRI", first, end, RR_MARK_INTERP);
    stream_motion(line, sizeof(line), r->window_number, first, end);
    printf("#END,%lu\n", (unsigned long)r->window_number);
    fflush(stdout);
}
#endif /* !SEGMENT_OUTPUT_BLE */

void classifier_task(void *arg)
{
    (void)arg;
    rr_window_t window;
    ESP_LOGI(TAG, "Consumer task ready; waiting for RR windows");
    for (;;) {
        if (xQueueReceive(s_window_queue, &window, portMAX_DELAY) != pdTRUE) continue;
        classification_result_t result = {0};
        result.window_number = window.window_number;
        result.start_time_us = window.start_time_us;
        result.end_time_us = window.end_time_us;
        result.quality_valid = window.quality_valid;
        result.decision_score = NAN;
        result.motion_g = NAN;
        for (int i = 0; i < 5; ++i) result.features[i] = NAN;

        /* Motion is handled upstream: intervals overlapping motion were replaced
           by interpolation in acquisition.c. Only reject windows that are mostly
           synthetic. Motion summary is kept for the debug log. */
        result.interp_count = window.interp_count;
        result.interp_gated = window.interp_count > RR_INTERP_MAX_PER_WINDOW;
        motion_summary_t mot;
        bool motion_ok = motion_get_summary(window.start_time_us, window.end_time_us, &mot)
                         && mot.coverage >= MOTION_MIN_COVERAGE;
        if (motion_ok) result.motion_g = mot.worst_sec_g;

        int64_t start = esp_timer_get_time();
        if (!window.quality_valid || result.interp_gated) {
            result.code = CLASSIFICATION_INCONCLUSIVE;
        } else {
            compute_features(window.rr_s, result.features);
            result.decision_score = svm_decision(result.features);
            result.code = (result.decision_score >= SVM_THRESHOLD)
                              ? CLASSIFICATION_POSSIBLE_AF
                              : CLASSIFICATION_NO_AF;
        }
        int64_t elapsed_us = esp_timer_get_time() - start;

        /* Required per-window serial debug record. */
        printf("\n[WINDOW %lu] RR=%d quality=%s duration=%.2fs\n",
               (unsigned long)window.window_number, RR_WINDOW_LENGTH,
               window.quality_valid ? "VALID" : "INVALID",
               (window.end_time_us - window.start_time_us) / 1e6);
        printf("  RR(s):");
        for (int i = 0; i < RR_WINDOW_LENGTH; ++i)   /* '*' = interpolated */
            printf(" %.3f%s", window.rr_s[i], (window.interp_mask >> i) & 1ULL ? "*" : "");
        printf("\n");
        printf("  FEATURES: nRMSSD=%.7f nSDNN=%.7f Shannon=%.7f SampEn=%.7f pNN50=%.7f\n",
               result.features[0], result.features[1], result.features[2],
               result.features[3], result.features[4]);
        if (motion_ok)
            printf("  MOTION: active=%u/%u s  worst_sec=%.4f g  peak=%.4f g  mean=%.4f g  "
                   "coverage=%.0f%%%s\n",
                   (unsigned)mot.active_secs, (unsigned)mot.total_secs, mot.worst_sec_g,
                   mot.peak_g, mot.mean_g, mot.coverage * 100.0f,
                   "");
        else
            printf("  MOTION: n/a (coverage=%.0f%%)\n", mot.coverage * 100.0f);
        printf("  INTERPOLATED: %u/%d RR (max %d)%s\n", (unsigned)window.interp_count,
               RR_WINDOW_LENGTH, RR_INTERP_MAX_PER_WINDOW,
               result.interp_gated ? "  -> too many, SVM skipped" : "");
        printf("  SVM: score=%.8f threshold=%.8f inference=%lld us\n",
               result.decision_score, SVM_THRESHOLD, (long long)elapsed_us);
        printf("  CLASSIFICATION: 0x%02X (%s)\n", (unsigned)result.code,
               result.code == CLASSIFICATION_NO_AF ? "No AFib detected" :
               result.code == CLASSIFICATION_POSSIBLE_AF ? "Possible AFib" :
               result.interp_gated ? "Inconclusive (motion)" : "Inconclusive");

        if (result.code == CLASSIFICATION_POSSIBLE_AF) memory_store_af_event(&result);
        esp_err_t ble_err = ble_send_classification((uint8_t)result.code);
        if (ble_err == ESP_OK) printf("  BLE: notification sent (0x%02X)\n", (unsigned)result.code);
        else printf("  BLE: not sent (0x%02X, err=%s); waiting for subscribed client\n",
                    (unsigned)result.code, esp_err_to_name(ble_err));

#if SEGMENT_OUTPUT_BLE
        fflush(stdout);
        seg_ble_send(&result, SVM_THRESHOLD);   /* logs its own result; no-op if no phone */
#else
        stream_window_serial(&result);
#endif
        fflush(stdout);
    }
}