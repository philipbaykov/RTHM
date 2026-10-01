/*
 * init.c
 *
 * MAX30003 ECG AFE (MAX30003WING) bring-up over SPI2_HOST on ESP32-S3,
 * using ESP-IDF's spi_master driver and FreeRTOS (task + vTaskDelay).
 * Streams raw signed ECG samples over the console (USB/serial) via printf.
 *
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "MAX30003";

/* ===================== BOARD-SPECIFIC PINS (FILL IN) ===================== */
#define PIN_MOSI    GPIO_NUM_11 
#define PIN_MISO    GPIO_NUM_13   
#define PIN_SCLK    GPIO_NUM_12   
#define PIN_CS      GPIO_NUM_10   

#define SPI_HOST_USED   SPI2_HOST
#define SPI_CLOCK_HZ    (1 * 1000 * 1000)   /* 1 MHz for bring-up; datasheet max 12 MHz */

/* ===================== MAX30003 REGISTER ADDRESSES ===================== */
#define REG_SW_RST          0x08
#define REG_SYNCH           0x09
#define REG_FIFO_RST        0x0A
#define REG_INFO            0x0F
#define REG_CNFG_GEN        0x10
#define REG_CNFG_EMUX       0x14
#define REG_CNFG_ECG        0x15
#define REG_ECG_FIFO        0x21

static spi_device_handle_t s_spi;

/* ===================== LOW-LEVEL SPI TRANSACTIONS ===================== */

static void max30003_write_reg(uint8_t addr, uint32_t data24)
{
    uint8_t tx[4];
    tx[0] = (uint8_t)((addr << 1) | 0x00);   /* write */
    tx[1] = (uint8_t)((data24 >> 16) & 0xFF);
    tx[2] = (uint8_t)((data24 >> 8) & 0xFF);
    tx[3] = (uint8_t)(data24 & 0xFF);

    spi_transaction_t t = {
        .length = 32,
        .tx_buffer = tx,
        .rx_buffer = NULL,
    };
    ESP_ERROR_CHECK(spi_device_transmit(s_spi, &t));
}

static uint32_t max30003_read_reg(uint8_t addr)
{
    uint8_t tx[4] = { (uint8_t)((addr << 1) | 0x01), 0x00, 0x00, 0x00 };
    uint8_t rx[4] = { 0 };

    spi_transaction_t t = {
        .length = 32,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    ESP_ERROR_CHECK(spi_device_transmit(s_spi, &t));

    return ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];
}

static void spi_init(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI_HOST_USED, &buscfg, SPI_DMA_DISABLED));

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = SPI_CLOCK_HZ,
        .mode = 0,               /* CPOL=0, CPHA=0 */
        .spics_io_num = PIN_CS,
        .queue_size = 4,
        .flags = 0,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI_HOST_USED, &devcfg, &s_spi));
}

/* ===================== MAX30003 CONFIGURATION SEQUENCE ===================== */

static void max30003_configure(void)
{
    max30003_write_reg(REG_SW_RST, 0x000000);
    vTaskDelay(pdMS_TO_TICKS(10));   /* settle time; datasheet gives no
                                         explicit minimum, 10ms is a
                                         conservative starting point */

    /* CNFG_GEN: FMSTR=10 (32000Hz internal master derived from the
     * 32.768kHz crystal) + EN_ECG=1. Resistive lead-biasing left
     * disabled here (minimal bring-up set); revisit if electrodes show
     * poor common-mode behavior. */
    uint32_t cnfg_gen = 0;
    cnfg_gen |= (0b01 << 20);   /* FMSTR[1:0] = 01 -> 32kHz PLL, target 125SPS */
    cnfg_gen |= (1    << 19);   /* EN_ECG = 1 */
    max30003_write_reg(REG_CNFG_GEN, cnfg_gen);

    /* CNFG_ECG: RATE=10 (125sps, only valid RATE when FMSTR=10),
     * GAIN=01 (40V/V), DHPF=1 (0.5Hz), DLPF=01 (~40Hz) */
    uint32_t cnfg_ecg = 0;
    cnfg_ecg |= (0b10 << 22);   /* RATE = 125sps */
    cnfg_ecg |= (0b01 << 16);   /* GAIN = 40V/V */
    cnfg_ecg |= (1    << 14);   /* DHPF = 0.5Hz */
    cnfg_ecg |= (0b01 << 12);   /* DLPF ~40Hz */
    max30003_write_reg(REG_CNFG_ECG, cnfg_ecg);

    /* CNFG_EMUX: close ECG input switches (OPENP=0, OPENN=0) -- these
     * are OPEN/isolated by default; without this write, no real signal
     * reaches the ADC. */
    max30003_write_reg(REG_CNFG_EMUX, 0x000000);

    /* INFO: Read-only register for serial info. INFO[23:20] is 0101 bit
     * pattern, and INFO[19:16] is an internal serial number. Use to confirm 
     * SPI read operation. */
    uint8_t info = ((max30003_read_reg(REG_INFO) >> 16) & 0xFF);
    printf("MAX30003 INFO 0x%02X\n", info);

    /* SYNCH: start ECG acquisition ("Time Zero"), clears FIFO + DSP
     * filter state. Must follow the configuration writes above. */
    max30003_write_reg(REG_SYNCH, 0x000000);

    ESP_LOGI(TAG, "MAX30003 configured: 125sps, 40V/V gain");
}

/* ===================== ECG FIFO SAMPLE DECODE ===================== */

#define ETAG_FAST           0b001
#define ETAG_FAST_EOF       0b011
#define ETAG_EMPTY          0b110
#define ETAG_OVERFLOW       0b111

/* Returns true if raw contained a usable voltage sample; sign-extends
 * the 18-bit two's-complement value into *sample. */
static bool decode_ecg_fifo_word(uint32_t raw, int32_t *sample)
{
    uint8_t etag = (raw >> 3) & 0x07;

    if (etag == ETAG_EMPTY) {
        return false;                   /* nothing new */
    }
    if (etag == ETAG_OVERFLOW) {
        ESP_LOGW(TAG, "FIFO overflow, issuing FIFO_RST");
        max30003_write_reg(REG_FIFO_RST, 0x000000);
        return false;
    }
    if (etag == ETAG_FAST || etag == ETAG_FAST_EOF) {
        return false;                   /* valid time step, invalid voltage */
    }

    /* ETAG_VALID / ETAG_VALID_EOF: 18-bit two's complement,
       left-justified in bits [23:6] */
    int32_t raw18 = (int32_t)((raw >> 6) & 0x3FFFF);
    if (raw18 & 0x20000) {
        raw18 |= (int32_t)0xFFFC0000;   /* sign-extend 18 -> 32 bits */
    }
    *sample = raw18;
    return true;
}

/* ===================== ECG POLLING TASK ===================== */

static void ecg_task(void *arg)
{
    (void)arg;

    spi_init();
    max30003_configure();

    ESP_LOGI(TAG, "Starting ECG FIFO polling loop");

    const TickType_t poll_period = pdMS_TO_TICKS(10); /* < 5ms sample period
                                    at 200sps, leaves margin so we don't
                                    fall behind the FIFO */
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        uint32_t raw = max30003_read_reg(REG_ECG_FIFO);
        int32_t sample;
        if (decode_ecg_fifo_word(raw, &sample)) {
            printf("%ld\n", (long)sample);
        }
        /* Paces the loop to a fixed period regardless of how long the
           body above took, rather than a fixed delay after the fact --
           keeps polling cadence steady relative to the 200sps stream. */
        vTaskDelayUntil(&last_wake, poll_period);
    }
}

/* ===================== ENTRY POINT ===================== */

void app_main(void)
{
    /* Pin the ECG task to core 1, leaving core 0 free for Wi-Fi/BT
       stack activity (if later enabled) or other application tasks,
       so SPI polling timing isn't disturbed by unrelated work. */
    xTaskCreatePinnedToCore(ecg_task, "ecg_task", 4096, NULL,
                             configMAX_PRIORITIES - 2, NULL, 1);
}