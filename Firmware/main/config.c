#include "config.h"
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "MAX30003";
#define SPI_HOST_USED SPI2_HOST
#define SPI_CLOCK_HZ (1 * 1000 * 1000)

/* MAX30003 register map */
enum {
    REG_EN_INT = 0x02, REG_EN_INT2 = 0x03, REG_MNGR_INT = 0x04,
    REG_SW_RST = 0x08, REG_SYNCH = 0x09, REG_FIFO_RST = 0x0A,
    REG_INFO = 0x0F, REG_CNFG_GEN = 0x10, REG_CNFG_EMUX = 0x14,
    REG_CNFG_ECG = 0x15, REG_CNFG_RTOR1 = 0x1D,
    REG_ECG_FIFO = 0x21, REG_RTOR = 0x25
};

/* Register config */
#define CNFG_GEN_VAL   ((1u << 20) | (1u << 19) | (1u << 4) | (3u)) /* PLL OUT = 32KHz,100MOHM bias on ECGP/ECGN */
#define CNFG_EMUX_VAL  0x000000u /* useless lol */
#define CNFG_ECG_VAL   ((0x1u << 23) | (0x1u << 16) | (1u << 14) | (0x1u << 12)) /* 125sps, 40v/v fixed gain for now. 0.5hz-100hz BW*/
#define CNFG_RTOR1_VAL ((0x3u << 20) | (0xFu << 16) | (1u << 15) | (0x2u << 12) | (0x6u << 8)) /* R-detect; revisit */
#define MNGR_INT_VAL   ((31u << 19) | (0x1u << 4) | (1u << 2)) /* EINT fires every 32 samples */
#define EN_INT_VAL     ((1u << 23) | 0x3u) /* EINT ON INTB, RRINT ON INT2B. OPEN DRAIN 125KOHM PULL UP */
#define EN_INT2_VAL    ((1u << 10) | 0x3u)

enum { ETAG_VALID = 0, ETAG_FAST = 1, ETAG_VALID_EOF = 2,
       ETAG_FAST_EOF = 3, ETAG_EMPTY = 6, ETAG_OVERFLOW = 7 };

static spi_device_handle_t s_spi;
static TaskHandle_t s_acq_task;

static spi_device_handle_t s_spi;
static TaskHandle_t s_acq_task;
static SemaphoreHandle_t s_spi_mutex;

/* MAX30003 3-byte register write */
static void max_write(uint8_t reg, uint32_t data24)
{
    uint8_t tx[4] = {
        (uint8_t)(reg << 1),
        (uint8_t)(data24 >> 16),
        (uint8_t)(data24 >> 8),
        (uint8_t)data24
    };

    spi_transaction_t t = {0};
    t.length = 32;
    t.tx_buffer = tx;

    xSemaphoreTake(s_spi_mutex, portMAX_DELAY); // lock spi bus on writes; seeing issues with 2x drivers at the same time
    esp_err_t err = spi_device_polling_transmit(s_spi, &t);
    xSemaphoreGive(s_spi_mutex); // release

    ESP_ERROR_CHECK(err);
}

/* MAX30003 register read (req + resp) */
static uint32_t max_read(uint8_t reg)
{
    uint8_t tx[4] = {(uint8_t)((reg << 1) | 1u), 0, 0, 0};
    uint8_t rx[4] = {0};

    spi_transaction_t t = {0};
    t.length = 32;
    t.tx_buffer = tx;
    t.rx_buffer = rx;

    xSemaphoreTake(s_spi_mutex, portMAX_DELAY); // lock spi bus on writes; seeing issues with 2x drivers at the same time
    esp_err_t err = spi_device_polling_transmit(s_spi, &t);
    xSemaphoreGive(s_spi_mutex); // release

    ESP_ERROR_CHECK(err);

    return ((uint32_t)rx[1] << 16) |
           ((uint32_t)rx[2] << 8) |
           rx[3];
}

esp_err_t config_init(void)
{
    s_spi_mutex = xSemaphoreCreateMutex();

    ESP_RETURN_ON_FALSE(
        s_spi_mutex != NULL,
        ESP_ERR_NO_MEM,
        TAG,
        "Failed to create SPI mutex"
    );
    // Master, disable qspi driver
    spi_bus_config_t bus = {0};
    bus.mosi_io_num = PIN_SPI_MOSI;
    bus.miso_io_num = PIN_SPI_MISO;
    bus.sclk_io_num = PIN_SPI_SCLK;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 4;
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI_HOST_USED, &bus, SPI_DMA_DISABLED), TAG, "SPI bus init");

    // 1MHz sclk for now - lower as needed
    spi_device_interface_config_t dev = {0};
    dev.clock_speed_hz = SPI_CLOCK_HZ;
    dev.mode = 0;
    dev.spics_io_num = PIN_SPI_CS;
    dev.queue_size = 1;
    ESP_RETURN_ON_ERROR(spi_bus_add_device(SPI_HOST_USED, &dev, &s_spi), TAG, "SPI device add");

    max_write(REG_SW_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    max_write(REG_CNFG_GEN, CNFG_GEN_VAL);
    max_write(REG_CNFG_EMUX, CNFG_EMUX_VAL);
    max_write(REG_CNFG_ECG, CNFG_ECG_VAL);
    max_write(REG_CNFG_RTOR1, CNFG_RTOR1_VAL);
    max_write(REG_MNGR_INT, MNGR_INT_VAL);
    max_write(REG_EN_INT, EN_INT_VAL);
    max_write(REG_EN_INT2, EN_INT2_VAL);

    uint32_t info = max_read(REG_INFO);
    if ((info >> 20) != 0x5) {
        ESP_LOGE(TAG, "MAX30003 INFO=0x%06lx; expected 0x5xxxxx", (unsigned long)info);
        return ESP_ERR_INVALID_RESPONSE;
    }
    ESP_LOGI(TAG, "MAX30003 ready: INFO=0x%06lx, ECG=500 sps, RTOR enabled", (unsigned long)info);
    return ESP_OK;
}

static void IRAM_ATTR gpio_isr(void *arg)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    if (s_acq_task) {
        xTaskNotifyFromISR(s_acq_task, (uint32_t)(uintptr_t)arg, eSetBits,
                           &higher_priority_task_woken);
    }
    if (higher_priority_task_woken) portYIELD_FROM_ISR();
}

void config_start_interrupts(TaskHandle_t acquisition_task)
{
    s_acq_task = acquisition_task;
    gpio_config_t io = {0};
    io.pin_bit_mask = (1ULL << PIN_MAX_INTB) | (1ULL << PIN_MAX_INT2B);
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_NEGEDGE;
    ESP_ERROR_CHECK(gpio_config(&io));
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_MAX_INTB, gpio_isr, (void *)(uintptr_t)ACQ_EVENT_EINT));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_MAX_INT2B, gpio_isr, (void *)(uintptr_t)ACQ_EVENT_RRINT));
}

void config_start_acquisition(void)
{
    vTaskDelay(pdMS_TO_TICKS(100)); /* pll lock */
    max_write(REG_SYNCH, 0); /* global sync */
    ESP_LOGI(TAG, "MAX30003 synchronized; acquisition started");
}

int config_read_ecg_fifo(int32_t *out, int capacity)
{
    static int32_t last_sample;
    int n = 0;
    if (!out || capacity <= 0) return 0;
    int limit = capacity < MAX30003_FIFO_CHUNK_SAMPLES ? capacity : MAX30003_FIFO_CHUNK_SAMPLES;
    for (int i = 0; i < limit; ++i) {
        uint32_t raw = max_read(REG_ECG_FIFO);
        uint8_t etag = (raw >> 3) & 0x07;
        if (etag == ETAG_EMPTY) break;
        if (etag == ETAG_OVERFLOW) {
            ESP_LOGE(TAG, "ECG FIFO overflow; resetting FIFO (data gap)");
            max_write(REG_FIFO_RST, 0);
            return -1;
        }
        if (etag == ETAG_VALID || etag == ETAG_VALID_EOF) {
            int32_t v = (int32_t)((raw >> 6) & 0x3FFFF);
            if (v & 0x20000) v -= 0x40000;
            last_sample = v;
        }
        /* FAST tags have an invalid voltage but still represent a sample time. */
        if (etag == ETAG_VALID || etag == ETAG_VALID_EOF || etag == ETAG_FAST || etag == ETAG_FAST_EOF) {
            out[n++] = last_sample;
        } else {
            ESP_LOGW(TAG, "Unexpected ECG FIFO tag %u", etag);
            break;
        }
        if (etag == ETAG_VALID_EOF || etag == ETAG_FAST_EOF) break;
    }
    return n;
}

float config_read_rr_seconds(void)
{
    uint32_t raw = max_read(REG_RTOR); /* CLR_RRINT=01: RTOR read clears RRINT */
    uint32_t rtor = (raw >> 10) & 0x3FFFu;
    return (float)rtor * MAX30003_RTOR_LSB_S;
}
