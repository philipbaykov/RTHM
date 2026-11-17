#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define RR_WINDOW_LENGTH 60
#define RR_WINDOW_STRIDE 10

/* Motion interpolation (acquisition.c). GUESSES - tune on real recordings. */
#define RR_INTERP_MAX_GAP_S       8.0f  /* longer corrupted spans aren't interpolated; RR history restarts */
#define RR_INTERP_MAX_PER_WINDOW  12    /* >20% synthetic intervals in a window -> inconclusive */

typedef enum {
    CLASSIFICATION_NO_AF = 0x00,
    CLASSIFICATION_POSSIBLE_AF = 0x01,
    CLASSIFICATION_INCONCLUSIVE = 0x02,
} classification_code_t;

typedef struct {
    float rr_s[RR_WINDOW_LENGTH];
    int64_t end_time_us;
    int64_t start_time_us;
    uint32_t window_number;
    bool quality_valid;
    uint64_t interp_mask;   /* bit i set -> rr_s[i] was interpolated (motion) */
    uint8_t interp_count;
} rr_window_t;

typedef struct {
    uint32_t window_number;
    classification_code_t code;
    float features[5];
    float decision_score;
    int64_t start_time_us;
    int64_t end_time_us;
    bool quality_valid;
    float motion_g;        /* highest 1-s mean dynamic accel in the window (g); NAN if unavailable */
    uint8_t interp_count;  /* RR intervals in the window that were interpolated */
    bool interp_gated;     /* true if SVM was skipped: too many interpolated intervals */
} classification_result_t;

esp_err_t classifier_init(void);
bool classifier_submit_rr_window(const rr_window_t *window);
void classifier_task(void *arg);
