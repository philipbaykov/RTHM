#include "ble.h"
#include <string.h>
#include <stdbool.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"
#include "host/ble_att.h"
#include "os/os_mbuf.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "RHYTHM_BLE";

/* UUID byte arrays are in BLE little-endian order. The canonical UUID strings
 * are exposed in ble.h / README for the Android app configuration. */
static const ble_uuid128_t s_service_uuid = BLE_UUID128_INIT(
    0x00, 0x10, 0x8b, 0x5e, 0x7c, 0x2a, 0x3d, 0x9f,
    0x52, 0x4a, 0x4b, 0x6f, 0x01, 0x00, 0x6e, 0x7b);
static const ble_uuid128_t s_classification_uuid = BLE_UUID128_INIT(
    0x00, 0x10, 0x8b, 0x5e, 0x7c, 0x2a, 0x3d, 0x9f,
    0x52, 0x4a, 0x4b, 0x6f, 0x02, 0x00, 0x6e, 0x7b);
static const ble_uuid128_t s_segment_uuid = BLE_UUID128_INIT(
    0x00, 0x10, 0x8b, 0x5e, 0x7c, 0x2a, 0x3d, 0x9f,
    0x52, 0x4a, 0x4b, 0x6f, 0x03, 0x00, 0x6e, 0x7b);

static uint16_t s_classification_value_handle;
static uint16_t s_segment_value_handle;
static uint16_t s_connection_handle = BLE_HS_CONN_HANDLE_NONE;
static uint8_t s_last_classification = 0x02;
static bool s_notifications_enabled;
static bool s_segment_notify_enabled;
static uint8_t s_own_addr_type;
static portMUX_TYPE s_ble_mux = portMUX_INITIALIZER_UNLOCKED;

static int classification_access(uint16_t conn_handle, uint16_t attr_handle,
                                 struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        return os_mbuf_append(ctxt->om, &s_last_classification, sizeof(s_last_classification)) == 0
                   ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

/* Notify-only: nothing to read. */
static int segment_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)attr_handle; (void)ctxt; (void)arg;
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_chr_def s_characteristics[] = {
    {
        .uuid = &s_classification_uuid.u,
        .access_cb = classification_access,
        .val_handle = &s_classification_value_handle,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
    },
    {
        .uuid = &s_segment_uuid.u,
        .access_cb = segment_access,
        .val_handle = &s_segment_value_handle,
        .flags = BLE_GATT_CHR_F_NOTIFY,
    },
    {0}
};

static const struct ble_gatt_svc_def s_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_service_uuid.u,
        .characteristics = s_characteristics,
    },
    {0}
};

static void start_advertising(void);

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            portENTER_CRITICAL(&s_ble_mux);
            s_connection_handle = event->connect.conn_handle;
            s_notifications_enabled = false;
            s_segment_notify_enabled = false;
            portEXIT_CRITICAL(&s_ble_mux);
            ESP_LOGI(TAG, "Phone connected; waiting for CCCD notification subscription");
        } else {
            ESP_LOGW(TAG, "Connection failed; restarting advertising");
            start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Phone disconnected; restarting advertising");
        portENTER_CRITICAL(&s_ble_mux);
        s_connection_handle = BLE_HS_CONN_HANDLE_NONE;
        s_notifications_enabled = false;
        s_segment_notify_enabled = false;
        portEXIT_CRITICAL(&s_ble_mux);
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_classification_value_handle) {
            portENTER_CRITICAL(&s_ble_mux);
            s_notifications_enabled = event->subscribe.cur_notify;
            portEXIT_CRITICAL(&s_ble_mux);
            ESP_LOGI(TAG, "Classification notifications %s",
                     event->subscribe.cur_notify ? "enabled" : "disabled");
        } else if (event->subscribe.attr_handle == s_segment_value_handle) {
            portENTER_CRITICAL(&s_ble_mux);
            s_segment_notify_enabled = event->subscribe.cur_notify;
            portEXIT_CRITICAL(&s_ble_mux);
            ESP_LOGI(TAG, "ECG segment notifications %s",
                     event->subscribe.cur_notify ? "enabled" : "disabled");
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "ATT MTU now %u (%u ECG samples per segment packet)",
                 (unsigned)event->mtu.value, (unsigned)((event->mtu.value - 10) / 3));
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(TAG, "Advertising complete; restarting");
        start_advertising();
        return 0;

    default:
        return 0;
    }
}

static void start_advertising(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)RHYTHM_BLE_DEVICE_NAME;
    fields.name_len = strlen(RHYTHM_BLE_DEVICE_NAME);
    fields.name_is_complete = 1;
    /* Keep the legacy 31-byte advertisement within its limit. The complete
       128-bit service UUID is placed in the scan response instead. */
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_set_fields failed: %d", rc);
        return;
    }
    struct ble_hs_adv_fields rsp = {0};
    rsp.uuids128 = (ble_uuid128_t *)&s_service_uuid;
    rsp.num_uuids128 = 1;
    rsp.uuids128_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_rsp_set_fields failed: %d", rc);
        return;
    }

    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc != 0) ESP_LOGE(TAG, "ble_gap_adv_start failed: %d", rc);
    else ESP_LOGI(TAG, "Advertising as %s", RHYTHM_BLE_DEVICE_NAME);
}

static void on_sync(void)
{
    int rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "Address inference failed: %d", rc);
        return;
    }
    start_advertising();
}

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "NimBLE host reset; reason=%d", reason);
}

static void nimble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_init(void)
{
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_svc_gap_device_name_set(RHYTHM_BLE_DEVICE_NAME));
    ESP_ERROR_CHECK(ble_gatts_count_cfg(s_services));
    ESP_ERROR_CHECK(ble_gatts_add_svcs(s_services));
    nimble_port_freertos_init(nimble_host_task);
    ESP_LOGI(TAG, "NimBLE initialized; no pairing/bonding required");
    return ESP_OK;
}

esp_err_t ble_send_classification(uint8_t result)
{
    uint16_t conn;
    bool enabled;
    portENTER_CRITICAL(&s_ble_mux);
    s_last_classification = result;
    conn = s_connection_handle;
    enabled = s_notifications_enabled;
    portEXIT_CRITICAL(&s_ble_mux);

    if (conn == BLE_HS_CONN_HANDLE_NONE || !enabled) return ESP_ERR_INVALID_STATE;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(&result, sizeof(result));
    if (!om) return ESP_ERR_NO_MEM;
    int rc = ble_gatts_notify_custom(conn, s_classification_value_handle, om);
    if (rc != 0) {
        ESP_LOGW(TAG, "Notification failed: rc=%d", rc);
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool ble_segment_ready(void)
{
    bool ok;
    portENTER_CRITICAL(&s_ble_mux);
    ok = s_connection_handle != BLE_HS_CONN_HANDLE_NONE && s_segment_notify_enabled;
    portEXIT_CRITICAL(&s_ble_mux);
    return ok;
}

uint16_t ble_segment_max_payload(void)
{
    uint16_t conn;
    portENTER_CRITICAL(&s_ble_mux);
    conn = s_connection_handle;
    portEXIT_CRITICAL(&s_ble_mux);
    if (conn == BLE_HS_CONN_HANDLE_NONE) return 0;
    uint16_t mtu = ble_att_mtu(conn);
    return mtu > 3 ? (uint16_t)(mtu - 3) : 0;
}

esp_err_t ble_segment_notify(const void *data, uint16_t len)
{
    uint16_t conn;
    portENTER_CRITICAL(&s_ble_mux);
    conn = s_segment_notify_enabled ? s_connection_handle : BLE_HS_CONN_HANDLE_NONE;
    portEXIT_CRITICAL(&s_ble_mux);
    if (conn == BLE_HS_CONN_HANDLE_NONE) return ESP_ERR_INVALID_STATE;

    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (!om) return ESP_ERR_NO_MEM;                      /* mbuf pool empty: retry shortly */
    int rc = ble_gatts_notify_custom(conn, s_segment_value_handle, om);   /* consumes om */
    if (rc == 0) return ESP_OK;
    if (rc == BLE_HS_ENOMEM) return ESP_ERR_NO_MEM;
    if (rc == BLE_HS_ENOTCONN) return ESP_ERR_INVALID_STATE;
    ESP_LOGW(TAG, "Segment notify failed: rc=%d", rc);
    return ESP_FAIL;
}
