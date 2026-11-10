#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define RR_WINDOW_LENGTH 60
#define RR_WINDOW_STRIDE 10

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
} rr_window_t;

typedef struct {
    uint32_t window_number;
    classification_code_t code;
    float features[5];
    float decision_score;
    int64_t start_time_us;
    int64_t end_time_us;
    bool quality_valid;
} classification_result_t;

esp_err_t classifier_init(void);
bool classifier_submit_rr_window(const rr_window_t *window);
void classifier_task(void *arg);
