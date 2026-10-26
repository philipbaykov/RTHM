/*
 * main.cc - MAX30003 (SPI2) -> 187-sample window -> TFLite Micro CNN
 *
 * Flow:
 *   INTB  (EINT, every 16 unread FIFO samples) -> acquisition_task reads 16 samples
 *         -> appended to a 192-sample buffer -> first 187 go to the CNN.
 *   INT2B (RRINT) -> acquisition_task reads RTOR, prints it (read clears RRINT).
 *   While the CNN is running, incoming samples are read from the FIFO and dropped.
 *
 * All SPI traffic happens in acquisition_task (plus one-time setup in app_main
 * before interrupts are enabled), so no SPI locking is needed.
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h> // for memcpy
#include <math.h>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"

#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/system_setup.h"
#include "tensorflow/lite/schema/schema_generated.h"

#include "model_data.h"

// ===================== BOARD-SPECIFIC PINS (FILL IN) =====================
// Use the GPIO_NUM_xx form, e.g.  #define PIN_SPI_MOSI GPIO_NUM_11
// The build will stop with a static_assert until all six are filled in.
#define PIN_SPI_MOSI GPIO_NUM_11
#define PIN_SPI_MISO GPIO_NUM_13
#define PIN_SPI_SCLK GPIO_NUM_12
#define PIN_SPI_CS GPIO_NUM_10
#define PIN_MAX_INTB  GPIO_NUM_9    // MAX30003 INTB  -> ECG FIFO threshold interrupt
#define PIN_MAX_INT2B GPIO_NUM_46    // MAX30003 INT2B -> R-to-R interrupt

#define STRINGIFY_(x) #x
#define STRINGIFY(x) STRINGIFY_(x)
#define REQUIRE_PIN(m) static_assert(sizeof(STRINGIFY(m)) > 1, #m " is blank - fill in a GPIO number")
REQUIRE_PIN(PIN_SPI_MOSI);
REQUIRE_PIN(PIN_SPI_MISO);
REQUIRE_PIN(PIN_SPI_SCLK);
REQUIRE_PIN(PIN_SPI_CS);
REQUIRE_PIN(PIN_MAX_INTB);
REQUIRE_PIN(PIN_MAX_INT2B);

#define SPI_HOST_USED SPI2_HOST
#define SPI_CLOCK_HZ (1 * 1000 * 1000) // bring-up speed; datasheet max is 12 MHz

static const char *TAG = "INFERENCE_SERVER";

// ===================== MAX30003 REGISTERS / SETTINGS =====================
namespace
{
  constexpr uint8_t REG_EN_INT = 0x02;
  constexpr uint8_t REG_EN_INT2 = 0x03;
  constexpr uint8_t REG_MNGR_INT = 0x04;
  constexpr uint8_t REG_SW_RST = 0x08;
  constexpr uint8_t REG_SYNCH = 0x09;
  constexpr uint8_t REG_FIFO_RST = 0x0A;
  constexpr uint8_t REG_INFO = 0x0F;
  constexpr uint8_t REG_CNFG_GEN = 0x10;
  constexpr uint8_t REG_CNFG_EMUX = 0x14;
  constexpr uint8_t REG_CNFG_ECG = 0x15;
  constexpr uint8_t REG_CNFG_RTOR1 = 0x1D;
  constexpr uint8_t REG_ECG_FIFO = 0x21;
  constexpr uint8_t REG_RTOR = 0x25;

  // CNFG_GEN : FMSTR=01 (32 kHz master) | EN_ECG | RBIASV=01 (reset default); rest default
  constexpr uint32_t CNFG_GEN_VAL = (0x1u << 20) | (1u << 19) | (0x1u << 2);
  // CNFG_EMUX: OPENP=0, OPENN=0 (close the ECG input switches; they reset to open)
  constexpr uint32_t CNFG_EMUX_VAL = 0x000000;
  // CNFG_ECG : RATE=10 (125 sps with FMSTR=01) | GAIN=01 (40 V/V) | DHPF=1 | DLPF=01
  constexpr uint32_t CNFG_ECG_VAL = (0x2u << 22) | (0x1u << 16) | (1u << 14) | (0x1u << 12);
  // CNFG_RTOR1: reset defaults (WNDW=0011, GAIN=1111, PAVG=10, PTSF=0011) + EN_RTOR
  constexpr uint32_t CNFG_RTOR1_VAL = (0x3u << 20) | (0xFu << 16) | (1u << 15) | (0x2u << 12) | (0x3u << 8);
  // MNGR_INT : EFIT=01111 (EINT at 16 unread samples) | CLR_RRINT=01 (clear on RTOR read)
  //            | CLR_SAMP=1 (reset default)
  constexpr uint32_t MNGR_INT_VAL = (15u << 19) | (0x1u << 4) | (1u << 2);
  // EN_INT   : EN_EINT | INTB_TYPE=11 (open-drain NMOS + internal 125k pull-up)
  constexpr uint32_t EN_INT_VAL = (1u << 23) | 0x3u;
  // EN_INT2  : EN_RRINT | INT2B_TYPE=11
  constexpr uint32_t EN_INT2_VAL = (1u << 10) | 0x3u;

  // ECG FIFO tags (ETAG = word[5:3])
  constexpr uint8_t ETAG_VALID = 0x0;
  constexpr uint8_t ETAG_FAST = 0x1;
  constexpr uint8_t ETAG_VALID_EOF = 0x2;
  constexpr uint8_t ETAG_FAST_EOF = 0x3;
  constexpr uint8_t ETAG_EMPTY = 0x6;
  constexpr uint8_t ETAG_OVERFLOW = 0x7;

  constexpr int RTOR_LSB_MS = 8; // 8.000 ms per LSB at FMSTR=01

  // ===================== WINDOWING =====================
  constexpr int kSamplesPerInt = 16;   // EFIT+1
  constexpr int kCollectSamples = 192; // 12 interrupts x 16 samples
  constexpr int kModelSamples = 187;   // CNN input length (last 5 collected samples are cut)

  constexpr uint32_t EVT_EINT = (1u << 0); // INTB fired
  constexpr uint32_t EVT_RRINT = (1u << 1); // INT2B fired

  spi_device_handle_t s_spi;
  TaskHandle_t s_acq_task = nullptr;
  TaskHandle_t s_inference_task = nullptr;

  int32_t s_ecg_buf[kCollectSamples]; // raw 18-bit codes, sign-extended
  int s_fill = 0;                     // only touched by acquisition_task

  std::atomic<bool> g_model_ready{false};
  std::atomic<bool> g_inference_busy{false};
} // namespace

// ===================== LOW-LEVEL SPI =====================
static void max_write(uint8_t reg, uint32_t data24)
{
  uint8_t tx[4] = {
      (uint8_t)(reg << 1), // R/W bit = 0 (write)
      (uint8_t)(data24 >> 16),
      (uint8_t)(data24 >> 8),
      (uint8_t)(data24),
  };
  spi_transaction_t t = {};
  t.length = 32;
  t.tx_buffer = tx;
  ESP_ERROR_CHECK(spi_device_polling_transmit(s_spi, &t));
}

static uint32_t max_read(uint8_t reg)
{
  uint8_t tx[4] = {(uint8_t)((reg << 1) | 1), 0, 0, 0}; // R/W bit = 1 (read)
  uint8_t rx[4] = {0};
  spi_transaction_t t = {};
  t.length = 32;
  t.tx_buffer = tx;
  t.rx_buffer = rx;
  ESP_ERROR_CHECK(spi_device_polling_transmit(s_spi, &t));
  return ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];
}

static void spi_init(void)
{
  spi_bus_config_t bus = {};
  bus.mosi_io_num = PIN_SPI_MOSI;
  bus.miso_io_num = PIN_SPI_MISO;
  bus.sclk_io_num = PIN_SPI_SCLK;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = 4;
  ESP_ERROR_CHECK(spi_bus_initialize(SPI_HOST_USED, &bus, SPI_DMA_DISABLED));

  spi_device_interface_config_t dev = {};
  dev.clock_speed_hz = SPI_CLOCK_HZ;
  dev.mode = 0; // CPOL=0, CPHA=0
  dev.spics_io_num = PIN_SPI_CS;
  dev.queue_size = 1;
  ESP_ERROR_CHECK(spi_bus_add_device(SPI_HOST_USED, &dev, &s_spi));
}

// ===================== MAX30003 CONFIGURATION =====================
static void max30003_configure(void)
{
  max_write(REG_SW_RST, 0x000000);
  vTaskDelay(pdMS_TO_TICKS(100));

  max_write(REG_CNFG_GEN, CNFG_GEN_VAL);
  max_write(REG_CNFG_EMUX, CNFG_EMUX_VAL);
  max_write(REG_CNFG_ECG, CNFG_ECG_VAL);
  max_write(REG_CNFG_RTOR1, CNFG_RTOR1_VAL);
  max_write(REG_MNGR_INT, MNGR_INT_VAL);
  max_write(REG_EN_INT, EN_INT_VAL);
  max_write(REG_EN_INT2, EN_INT2_VAL);

  // Sanity check of the SPI link: INFO[23:20] must read 0b0101
  // (the first read after a reset is invalid, but this is not the first command)
  uint32_t info = max_read(REG_INFO);
  if ((info >> 20) != 0x5)
  {
    ESP_LOGE(TAG, "MAX30003 INFO = 0x%06lX (expected 0x5xxxxx) - check wiring/pins", (unsigned long)info);
  }
  else
  {
    ESP_LOGI(TAG, "MAX30003 INFO = 0x%06lX, configured: 125 sps, 40 V/V", (unsigned long)info);
  }
}

// Starts recording ("time zero"): also clears the FIFO and DSP filters.
static void max30003_start(void)
{
  vTaskDelay(pdMS_TO_TICKS(100)); // let the PLL lock after CNFG_GEN before SYNCH
  max_write(REG_SYNCH, 0x000000);
}

// ===================== INTERRUPTS =====================
static void IRAM_ATTR gpio_isr_handler(void *arg)
{
  BaseType_t woken = pdFALSE;
  xTaskNotifyFromISR(s_acq_task, (uint32_t)(uintptr_t)arg, eSetBits, &woken);
  portYIELD_FROM_ISR(woken);
}

static void gpio_interrupts_init(void)
{
  gpio_config_t io = {};
  io.pin_bit_mask = (1ULL << (int)PIN_MAX_INTB) | (1ULL << (int)PIN_MAX_INT2B);
  io.mode = GPIO_MODE_INPUT;
  io.pull_up_en = GPIO_PULLUP_ENABLE; // INTB/INT2B are active-low, open-drain
  io.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io.intr_type = GPIO_INTR_NEGEDGE;
  ESP_ERROR_CHECK(gpio_config(&io));

  esp_err_t err = gpio_install_isr_service(0);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) // INVALID_STATE = already installed
  {
    ESP_ERROR_CHECK(err);
  }
  ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)PIN_MAX_INTB, gpio_isr_handler, (void *)(uintptr_t)EVT_EINT));
  ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)PIN_MAX_INT2B, gpio_isr_handler, (void *)(uintptr_t)EVT_RRINT));
}

// ===================== ECG FIFO READ =====================
// Reads up to 16 samples with 16 sequential single-word reads.
// Returns the number of samples stored in out[], or -1 on FIFO overflow.
static int read_fifo_chunk(int32_t *out)
{
  static int32_t last = 0;
  int n = 0;

  for (int i = 0; i < kSamplesPerInt; i++)
  {
    uint32_t raw = max_read(REG_ECG_FIFO);
    uint8_t etag = (raw >> 3) & 0x07;

    if (etag == ETAG_EMPTY)
    {
      break;
    }
    if (etag == ETAG_OVERFLOW)
    {
      ESP_LOGW(TAG, "ECG FIFO overflow, issuing FIFO_RST");
      max_write(REG_FIFO_RST, 0x000000);
      return -1;
    }

    if (etag == ETAG_VALID || etag == ETAG_VALID_EOF)
    {
      int32_t v = (int32_t)((raw >> 6) & 0x3FFFF); // 18-bit two's complement
      if (v & 0x20000)
      {
        v -= 0x40000;
      }
      last = v;
    }
    // FAST tags: voltage invalid but the time step is real -> hold the last value
    out[n++] = last;

    if (etag == ETAG_VALID_EOF || etag == ETAG_FAST_EOF)
    {
      break; // FIFO is drained
    }
  }
  return n;
}

static void handle_eint(void)
{
  // INTB stays low while >= 16 samples are unread, so keep reading until it releases.
  for (;;)
  {
    int32_t chunk[kSamplesPerInt];
    const int n = read_fifo_chunk(chunk);

    if (n < 0)
    {
      s_fill = 0; // overflow: samples were lost, restart the window
      break;
    }

    if (g_model_ready && !g_inference_busy)
    {
      for (int i = 0; i < n && s_fill < kCollectSamples; i++)
      {
        s_ecg_buf[s_fill++] = chunk[i];
      }
      if (s_fill >= kCollectSamples)
      {
        s_fill = 0;
        g_inference_busy = true; // from here on, samples are dropped until the CNN is done
        xTaskNotifyGive(s_inference_task);
      }
    }
    else
    {
      s_fill = 0; // CNN running (or not ready yet): drop the samples
    }

    if (n == 0 || gpio_get_level((gpio_num_t)PIN_MAX_INTB) != 0)
    {
      break;
    }
  }
}

static void handle_rrint(void)
{
  uint32_t raw = max_read(REG_RTOR); // reading RTOR clears RRINT (CLR_RRINT = 01)
  uint32_t rtor = (raw >> 10) & 0x3FFF;
  printf("RRINT: RTOR=%lu (~%lu ms)\n", (unsigned long)rtor, (unsigned long)(rtor * RTOR_LSB_MS));
}

static void acquisition_task(void *arg)
{
  (void)arg;
  for (;;)
  {
    uint32_t events = 0;
    xTaskNotifyWait(0, 0xFFFFFFFF, &events, portMAX_DELAY);

    if (events & EVT_EINT)
    {
      handle_eint();
    }
    if (events & EVT_RRINT)
    {
      handle_rrint();
    }
  }
}

// ===================== INPUT PREPARATION =====================
// ASSUMPTION - verify against the repo's training/preprocessing code:
// per-window min-max normalisation to [0, 1], then quantisation with the
// input tensor's scale / zero_point (as in the 187-sample MIT-BIH beat dataset).
static void prepare_input(const int32_t *samples, int n, TfLiteTensor *in)
{
  int32_t lo = samples[0];
  int32_t hi = samples[0];
  for (int i = 1; i < n; i++)
  {
    if (samples[i] < lo)
      lo = samples[i];
    if (samples[i] > hi)
      hi = samples[i];
  }
  const float range = (hi > lo) ? (float)(hi - lo) : 1.0f;
  const float scale = in->params.scale;
  const int zero_point = in->params.zero_point;

  for (int i = 0; i < n; i++)
  {
    float norm = (float)(samples[i] - lo) / range;
    int q = (int)lroundf(norm / scale) + zero_point;
    if (q < -128)
      q = -128;
    if (q > 127)
      q = 127;
    in->data.int8[i] = (int8_t)q;
  }
}

// Global space for TFLM variables
namespace
{
  const tflite::Model *model = nullptr;
  tflite::MicroInterpreter *interpreter = nullptr;
  TfLiteTensor *input = nullptr;
  TfLiteTensor *output = nullptr;

  constexpr int kTensorArenaSize = 100 * 1024;
  uint8_t tensor_arena[kTensorArenaSize];
} // namespace

void inference_task(void *arg)
{
  // 1. Load the model
  model = tflite::GetModel(model_tflite);
  if (model->version() != TFLITE_SCHEMA_VERSION)
  {
    ESP_LOGE(TAG, "Model version incompatible!");
    vTaskDelete(NULL);
  }
  // 2. Register ops
  tflite::MicroMutableOpResolver<11> op_resolver;
  op_resolver.AddConv2D();
  op_resolver.AddMaxPool2D();
  op_resolver.AddAveragePool2D();
  op_resolver.AddFullyConnected();
  op_resolver.AddSoftmax();
  op_resolver.AddDequantize();
  op_resolver.AddExpandDims();
  op_resolver.AddMul();
  op_resolver.AddAdd();
  op_resolver.AddReshape();
  op_resolver.AddMean();
  // 3. Instantiate the interpreter
  static tflite::MicroInterpreter static_interpreter(model, op_resolver, tensor_arena, kTensorArenaSize);
  interpreter = &static_interpreter;
  // 4. Allocate tensors
  if (interpreter->AllocateTensors() != kTfLiteOk)
  {
    ESP_LOGE(TAG, "AllocateTensors() failed! Increase kTensorArenaSize.");
    vTaskDelete(NULL);
  }
  // 5. Get tensor pointers
  input = interpreter->input(0);
  output = interpreter->output(0);

  ESP_LOGI(TAG, "Model initialized. Waiting for data from MAX30003 over SPI...");
  ESP_LOGI(TAG, "Expected input size: %d bytes.", input->bytes);

  // The window builder assumes an int8 input of exactly kModelSamples values
  if (input->type != kTfLiteInt8 || input->bytes != kModelSamples)
  {
    ESP_LOGE(TAG, "Unexpected input tensor (type %d, %d bytes); expected int8 x %d.",
             (int)input->type, (int)input->bytes, kModelSamples);
    vTaskDelete(NULL);
  }
  g_model_ready = true; // acquisition_task starts collecting windows from here on

  // --- MAIN LOOP: WAIT, RUN, RESPOND ---
  while (true)
  {
    // 1. WAIT FOR A FULL WINDOW FROM THE MAX30003 (replaces the UART read)
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    prepare_input(s_ecg_buf, kModelSamples, input);

    // 2. Measure inference time
    int64_t start_time = esp_timer_get_time();
    TfLiteStatus invoke_status = interpreter->Invoke();
    int64_t end_time = esp_timer_get_time();
    int64_t inference_time_us = end_time - start_time;

    if (invoke_status != kTfLiteOk)
    {
      ESP_LOGE(TAG, "Invoke() failed!");
      g_inference_busy = false; // resume collecting samples
      continue;
    }

    // 3. Dequantize the output and send results over serial
    TfLiteAffineQuantization *quant_params = (TfLiteAffineQuantization *)output->quantization.params;
    float scale = quant_params->scale->data[0];
    int zero_point = quant_params->zero_point->data[0];

    // START RESULT MARKER
    printf("---RESULT_START---\n");
    printf("TIME_US:%lld\n", inference_time_us);
    printf("DATA:");
    for (int i = 0; i < output->dims->data[1]; i++)
    {
      float probability = (output->data.int8[i] - zero_point) * scale;
      printf("%.6f%s", probability, (i == output->dims->data[1] - 1) ? "" : ",");
    }
    printf("\n");
    printf("---RESULT_END---\n");

    g_inference_busy = false; // resume collecting samples
  }
}

extern "C" void app_main(void)
{
  // SPI bus + MAX30003 registers (SYNCH is issued last, once interrupts are live)
  spi_init();
  max30003_configure();

  // Tasks: acquisition runs at a higher priority than inference so FIFO service
  // is never starved while the CNN is running.
  xTaskCreate(inference_task, "inference_task", 8192, NULL, 5, &s_inference_task);
  xTaskCreate(acquisition_task, "acq_task", 4096, NULL, 6, &s_acq_task);

  gpio_interrupts_init();
  max30003_start();
}