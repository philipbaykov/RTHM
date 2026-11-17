#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* MPU-6050 motion monitor used to gate AF classification during movement.
 *
 * Per-sample metric: "dynamic acceleration" = | |a| - lowpass(|a|) |, in g.
 * Subtracting a ~1 s low-pass of the magnitude removes gravity (and the
 * sensor's per-axis offset error) regardless of orientation.
 *
 * Samples are binned into 1-second buckets (mean + peak). A second is
 * "active" if its mean OR its peak exceeds the thresholds below. Any RR
 * interval overlapping an active second is treated as motion-corrupted and
 * replaced by interpolation (see acquisition.c). */

#define MOTION_SAMPLE_HZ          50
#define MOTION_SEC_MEAN_G         0.08f  /* GUESS: sustained movement within one second */
#define MOTION_SEC_PEAK_G         0.50f  /* GUESS: single jolt/impact (e.g. bumped electrode lead) */
#define MOTION_MIN_COVERAGE       0.50f


typedef struct {
    float mean_g;          /* mean dynamic accel over every sample in the window */
    float worst_sec_g;     /* highest 1-second mean in the window */
    float peak_g;          /* largest single sample in the window */
    uint16_t active_secs;  /* seconds exceeding MOTION_SEC_MEAN_G or MOTION_SEC_PEAK_G */
    uint16_t total_secs;   /* seconds spanned by the window */
    float coverage;        /* fraction of those seconds that had accel data */
} motion_summary_t;

esp_err_t motion_init(void);   /* non-fatal: returns error if the MPU-6050 isn't found */
void motion_task(void *arg);   /* samples at MOTION_SAMPLE_HZ; deletes itself if init failed */

/* Summarise motion over [start_us, end_us] (esp_timer time).
 * Returns false if the sensor is unavailable or no data covers the range
 * (out->coverage is still filled in). */
bool motion_get_summary(int64_t start_us, int64_t end_us, motion_summary_t *out);

/* True if any second overlapping [start_us, end_us] is active. False if the
 * sensor is unavailable (fail-open: no interpolation without accel data). */
bool motion_is_active(int64_t start_us, int64_t end_us);

/* Contiguous runs of active seconds overlapping [start_us, end_us], merged and
 * clipped to that range (esp_timer time). Same "active" test as above.
 * Returns the number of spans written (0 if none or no sensor). */
int motion_get_active_spans(int64_t start_us, int64_t end_us,
                            int64_t *span_start_us, int64_t *span_end_us, int max_spans);
