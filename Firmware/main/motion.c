#include "motion.h"
#include <math.h>
#include "config.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MPU6050";

/* MPU-6050 register map (subset) */
#define MPU_ADDR_AD0_LOW   0x68
#define MPU_ADDR_AD0_HIGH  0x69
#define REG_SMPLRT_DIV     0x19
#define REG_CONFIG         0x1A
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_WHO_AM_I       0x75

#define ACCEL_LSB_PER_G    8192.0f   /* +/-4 g full scale */
#define I2C_SPEED_HZ       400000
#define I2C_TIMEOUT_MS     20

/* One bucket per esp_timer second. Must exceed ECG_HISTORY_SECONDS so any
 * classification window can be looked up. Sums are integer micro-g so the
 * critical sections contain no floating-point work. */
#define BUCKET_COUNT 160
typedef struct {
    int64_t sec;        /* esp_timer second this bucket holds, -1 = empty */
    uint32_t sum_ug;    /* sum of dynamic accel samples, micro-g */
    uint32_t peak_ug;   /* largest single sample in this second, micro-g */
    uint16_t n;
} motion_bucket_t;

static motion_bucket_t s_buckets[BUCKET_COUNT];
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static bool s_ready;

static esp_err_t mpu_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t mpu_read(uint8_t reg, uint8_t *dst, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, dst, len, I2C_TIMEOUT_MS);
}

esp_err_t motion_init(void)
{
    for (int i = 0; i < BUCKET_COUNT; ++i) s_buckets[i].sec = -1;

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,  /* weak; breakout pull-ups do the real work */
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_bus), TAG, "I2C bus init");

    uint16_t addr;
    if (i2c_master_probe(s_bus, MPU_ADDR_AD0_LOW, 50) == ESP_OK) addr = MPU_ADDR_AD0_LOW;
    else if (i2c_master_probe(s_bus, MPU_ADDR_AD0_HIGH, 50) == ESP_OK) addr = MPU_ADDR_AD0_HIGH;
    else {
        ESP_LOGE(TAG, "No MPU-6050 at 0x68/0x69 (check SDA=%d SCL=%d, power, pull-ups)",
                 PIN_I2C_SDA, PIN_I2C_SCL);
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_SPEED_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev), TAG, "add device");

    uint8_t who = 0;
    ESP_RETURN_ON_ERROR(mpu_read(REG_WHO_AM_I, &who, 1), TAG, "WHO_AM_I read");
    if (who != 0x68) {
        /* Clone parts report other IDs but are usually register-compatible. */
        ESP_LOGW(TAG, "WHO_AM_I=0x%02X (expected 0x68); continuing", who);
    }

    ESP_RETURN_ON_ERROR(mpu_write(REG_PWR_MGMT_1, 0x80), TAG, "reset");     /* device reset */
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_RETURN_ON_ERROR(mpu_write(REG_PWR_MGMT_1, 0x01), TAG, "wake");      /* wake, PLL on gyro X */
    ESP_RETURN_ON_ERROR(mpu_write(REG_CONFIG, 0x03), TAG, "DLPF");          /* DLPF ~44 Hz accel BW */
    ESP_RETURN_ON_ERROR(mpu_write(REG_SMPLRT_DIV, 19), TAG, "rate");        /* 1 kHz / 20 = 50 Hz */
    ESP_RETURN_ON_ERROR(mpu_write(REG_ACCEL_CONFIG, 0x08), TAG, "range");   /* +/-4 g */

    s_ready = true;
    ESP_LOGI(TAG, "MPU-6050 ready at 0x%02X; %d Hz; active second = mean>%.3f g or peak>%.3f g",
             addr, MOTION_SAMPLE_HZ, MOTION_SEC_MEAN_G, MOTION_SEC_PEAK_G);
    return ESP_OK;
}

void motion_task(void *arg)
{
    (void)arg;
    if (!s_ready) {
        ESP_LOGW(TAG, "Motion task exiting: sensor not initialised (gating disabled)");
        vTaskDelete(NULL);
        return;
    }

    const TickType_t period = pdMS_TO_TICKS(1000 / MOTION_SAMPLE_HZ);
    TickType_t last_wake = xTaskGetTickCount();
    float mag_lp = 0.0f;
    bool primed = false;
    uint32_t read_errors = 0;

    for (;;) {
        vTaskDelayUntil(&last_wake, period ? period : 1);

        uint8_t raw[6];
        if (mpu_read(REG_ACCEL_XOUT_H, raw, sizeof(raw)) != ESP_OK) {
            if ((read_errors++ % 50) == 0) ESP_LOGW(TAG, "Accel read failed (%lu total)",
                                                    (unsigned long)read_errors);
            continue;
        }
        float ax = (int16_t)((raw[0] << 8) | raw[1]) / ACCEL_LSB_PER_G;
        float ay = (int16_t)((raw[2] << 8) | raw[3]) / ACCEL_LSB_PER_G;
        float az = (int16_t)((raw[4] << 8) | raw[5]) / ACCEL_LSB_PER_G;
        float mag = sqrtf(ax * ax + ay * ay + az * az);

        if (!primed) { mag_lp = mag; primed = true; }
        mag_lp += (mag - mag_lp) * (1.0f / MOTION_SAMPLE_HZ);   /* ~1 s time constant */
        float dyn_g = fabsf(mag - mag_lp);
        uint32_t dyn_ug = (uint32_t)(dyn_g * 1e6f + 0.5f);

        int64_t sec = esp_timer_get_time() / 1000000;
        motion_bucket_t *b = &s_buckets[sec % BUCKET_COUNT];
        portENTER_CRITICAL(&s_mux);
        if (b->sec != sec) { b->sec = sec; b->sum_ug = 0; b->peak_ug = 0; b->n = 0; }
        b->sum_ug += dyn_ug;
        if (dyn_ug > b->peak_ug) b->peak_ug = dyn_ug;
        b->n++;
        portEXIT_CRITICAL(&s_mux);
    }
}

bool motion_get_summary(int64_t start_us, int64_t end_us, motion_summary_t *out)
{
    if (!out) return false;
    *out = (motion_summary_t){0};
    if (!s_ready || end_us <= start_us) return false;
    if (start_us < 0) start_us = 0;
    int64_t s0 = start_us / 1000000;
    int64_t s1 = end_us / 1000000;
    if (s1 - s0 + 1 > BUCKET_COUNT) s0 = s1 - BUCKET_COUNT + 1;

    const uint32_t sec_mean_thr_ug = (uint32_t)(MOTION_SEC_MEAN_G * 1e6f);
    const uint32_t sec_peak_thr_ug = (uint32_t)(MOTION_SEC_PEAK_G * 1e6f);
    uint64_t sum_ug = 0;
    uint32_t n = 0, secs_with_data = 0, active = 0, worst_mean_ug = 0, peak_ug = 0;

    portENTER_CRITICAL(&s_mux);
    for (int64_t sec = s0; sec <= s1; ++sec) {
        const motion_bucket_t *b = &s_buckets[sec % BUCKET_COUNT];
        if (b->sec != sec || b->n == 0) continue;
        uint32_t mean_ug = b->sum_ug / b->n;
        sum_ug += b->sum_ug;
        n += b->n;
        secs_with_data++;
        if (mean_ug > worst_mean_ug) worst_mean_ug = mean_ug;
        if (b->peak_ug > peak_ug) peak_ug = b->peak_ug;
        if (mean_ug > sec_mean_thr_ug || b->peak_ug > sec_peak_thr_ug) active++;
    }
    portEXIT_CRITICAL(&s_mux);

    out->total_secs = (uint16_t)(s1 - s0 + 1);
    out->coverage = (float)secs_with_data / (float)out->total_secs;
    if (n == 0) return false;
    out->mean_g = (float)((double)sum_ug / n / 1e6);
    out->worst_sec_g = worst_mean_ug / 1e6f;
    out->peak_g = peak_ug / 1e6f;
    out->active_secs = (uint16_t)active;
    return true;
}

bool motion_is_active(int64_t start_us, int64_t end_us)
{
    motion_summary_t m;
    return motion_get_summary(start_us, end_us, &m) && m.active_secs > 0;
}

int motion_get_active_spans(int64_t start_us, int64_t end_us,
                            int64_t *span_start_us, int64_t *span_end_us, int max_spans)
{
    if (!s_ready || !span_start_us || !span_end_us || max_spans <= 0 || end_us <= start_us) return 0;
    if (start_us < 0) start_us = 0;
    int64_t s0 = start_us / 1000000;
    int64_t s1 = end_us / 1000000;
    if (s1 - s0 + 1 > BUCKET_COUNT) s0 = s1 - BUCKET_COUNT + 1;
    const int n_secs = (int)(s1 - s0 + 1);

    const uint32_t sec_mean_thr_ug = (uint32_t)(MOTION_SEC_MEAN_G * 1e6f);
    const uint32_t sec_peak_thr_ug = (uint32_t)(MOTION_SEC_PEAK_G * 1e6f);
    bool active[BUCKET_COUNT];
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < n_secs; ++i) {
        const motion_bucket_t *b = &s_buckets[(s0 + i) % BUCKET_COUNT];
        active[i] = b->sec == s0 + i && b->n &&
                    (b->sum_ug / b->n > sec_mean_thr_ug || b->peak_ug > sec_peak_thr_ug);
    }
    portEXIT_CRITICAL(&s_mux);

    int n = 0;
    for (int i = 0; i < n_secs && n < max_spans; ++i) {
        if (!active[i]) continue;
        int j = i;
        while (j + 1 < n_secs && active[j + 1]) ++j;           /* merge consecutive seconds */
        int64_t a = (s0 + i) * 1000000LL, b = (s0 + j + 1) * 1000000LL;
        span_start_us[n] = a > start_us ? a : start_us;
        span_end_us[n] = b < end_us ? b : end_us;
        n++;
        i = j;
    }
    return n;
}
