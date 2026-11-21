#include "seg_ble.h"
#include <math.h>
#include <string.h>
#include "ble.h"
#include "config.h"
#include "memory.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "SEG_BLE";

#define ECG_UV_PER_COUNT (1e6f / (131072.0f * 40.0f))   /* MAX30003 at 40 V/V (CNFG_ECG in config.c) */
#define HDR_LEN 5

static uint8_t s_pkt[256];

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_f32(uint8_t *p, float f) { uint32_t v; memcpy(&v, &f, 4); put_u32(p, v); }

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, size_t len)
{
    crc = ~crc;
    while (len--) {
        crc ^= *p++;
        for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

static void put_header(uint8_t type, uint16_t seg_id, uint16_t pkt_idx)
{
    s_pkt[0] = type;
    put_u16(s_pkt + 1, seg_id);
    put_u16(s_pkt + 3, pkt_idx);
}

/* Notify one packet, retrying while the BLE stack is out of buffers. */
static esp_err_t send_packet(uint16_t len, int64_t deadline_us)
{
    for (;;) {
        esp_err_t err = ble_segment_notify(s_pkt, len);
        if (err != ESP_ERR_NO_MEM) return err;
        if (esp_timer_get_time() > deadline_us) return ESP_ERR_TIMEOUT;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

esp_err_t seg_ble_send(const classification_result_t *r, float svm_threshold)
{
    if (!r) return ESP_ERR_INVALID_ARG;
    if (!ble_segment_ready()) return ESP_ERR_INVALID_STATE;   /* no phone subscribed: nothing to do */

    const uint16_t mtu = ble_segment_max_payload() + 3;
    uint16_t max_payload = mtu - 3;
    if (max_payload > sizeof(s_pkt)) max_payload = sizeof(s_pkt);
    if (mtu < SEG_BLE_MIN_MTU) {
        ESP_LOGW(TAG, "Window %lu not streamed: ATT MTU %u < %d (phone should request MTU 247)",
                 (unsigned long)r->window_number, (unsigned)mtu, SEG_BLE_MIN_MTU);
        return ESP_ERR_INVALID_SIZE;
    }

    uint64_t first = 0, end = 0;
    uint32_t n_samples = 0;
    if (memory_get_segment(r->start_time_us, r->end_time_us, &first, &end)) n_samples = (uint32_t)(end - first);
    if (n_samples > 0xFFFF) { first = end - 0xFFFF; n_samples = 0xFFFF; }   /* first_sample is u16 */

    const uint16_t seg_id = (uint16_t)r->window_number;
    const int64_t t0 = esp_timer_get_time();
    const int64_t deadline = t0 + (int64_t)SEG_BLE_TIMEOUT_MS * 1000;
    uint16_t pkt_idx = 0;

    /* START */
    put_header(SEG_PKT_START, seg_id, pkt_idx);
    uint8_t *p = s_pkt + HDR_LEN;
    uint8_t flags = (r->quality_valid ? 1u : 0u) | (r->interp_gated ? 2u : 0u) | (isfinite(r->motion_g) ? 4u : 0u);
    put_u32(p, r->window_number); p += 4;
    *p++ = (uint8_t)r->code;
    *p++ = flags;
    put_f32(p, r->decision_score); p += 4;
    put_f32(p, svm_threshold); p += 4;
    for (int i = 0; i < 5; ++i) { put_f32(p, r->features[i]); p += 4; }
    put_u16(p, ECG_SAMPLE_RATE_HZ); p += 2;
    put_f32(p, ECG_UV_PER_COUNT); p += 4;
    put_u32(p, n_samples); p += 4;
    *p++ = r->interp_count;
    put_f32(p, r->motion_g); p += 4;
    esp_err_t err = send_packet((uint16_t)(p - s_pkt), deadline);
    pkt_idx++;

    /* DATA */
    const uint32_t per_pkt = (max_payload - HDR_LEN - 2) / 3;
    static int32_t buf[(sizeof(s_pkt) - HDR_LEN - 2) / 3];
    uint32_t crc = 0, sent = 0;
    while (err == ESP_OK && sent < n_samples) {
        uint32_t want = n_samples - sent < per_pkt ? n_samples - sent : per_pkt;
        int got = memory_copy_samples(first + sent, buf, (int)want);
        if (got <= 0) { err = ESP_ERR_NOT_FOUND; break; }   /* overwritten in RAM: phone sees no END, drops it */
        put_header(SEG_PKT_DATA, seg_id, pkt_idx);
        put_u16(s_pkt + HDR_LEN, (uint16_t)sent);
        uint8_t *d = s_pkt + HDR_LEN + 2;
        for (int i = 0; i < got; ++i) {
            d[3 * i] = (uint8_t)buf[i];
            d[3 * i + 1] = (uint8_t)(buf[i] >> 8);
            d[3 * i + 2] = (uint8_t)(buf[i] >> 16);
        }
        crc = crc32_update(crc, d, (size_t)got * 3);
        err = send_packet((uint16_t)(HDR_LEN + 2 + got * 3), deadline);
        sent += (uint32_t)got;
        pkt_idx++;
    }

    /* END */
    if (err == ESP_OK) {
        put_header(SEG_PKT_END, seg_id, pkt_idx);
        put_u16(s_pkt + HDR_LEN, (uint16_t)(pkt_idx + 1));
        put_u32(s_pkt + HDR_LEN + 2, sent);
        put_u32(s_pkt + HDR_LEN + 6, crc);
        err = send_packet(HDR_LEN + 10, deadline);
        pkt_idx++;
    }

    int64_t ms = (esp_timer_get_time() - t0) / 1000;
    if (err == ESP_OK)
        ESP_LOGI(TAG, "Window %lu streamed: %lu samples in %u packets, %lld ms (MTU %u)",
                 (unsigned long)r->window_number, (unsigned long)sent, (unsigned)pkt_idx,
                 (long long)ms, (unsigned)mtu);
    else
        ESP_LOGW(TAG, "Window %lu stream aborted after %u packets / %lld ms: %s",
                 (unsigned long)r->window_number, (unsigned)pkt_idx, (long long)ms, esp_err_to_name(err));
    return err;
}
