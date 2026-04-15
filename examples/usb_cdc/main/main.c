#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_cdc_acm.h"
#include "sump.h"
#include "sump_io.h"

static const char *TAG = "main";

#define IO_RX_SIZE          256
#define IO_TX_SIZE          (32 * 1024)

static sump_io_t io;

// CDC RX callback — runs in USB ISR context, pushes into stream buffer
static void cdc_rx_callback(int itf, cdcacm_event_t *event)
{
    uint8_t buf[CONFIG_TINYUSB_CDC_RX_BUFSIZE];
    size_t rx_size = 0;
    esp_err_t ret = tinyusb_cdcacm_read(itf, buf, sizeof(buf), &rx_size);
    if (ret == ESP_OK && rx_size > 0) {
        // Send from ISR context — use zero timeout (best-effort)
        xStreamBufferSendFromISR(io.rx, buf, rx_size, NULL);
    }
}

// Task: drain sump_io tx stream, write to CDC
static void cdc_tx_task(void *arg)
{
    uint8_t buf[512];

    while (1) {
        size_t n = xStreamBufferReceive(io.tx, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (n > 0) {
            // CDC ACM has a limited TX FIFO; send in chunks
            size_t offset = 0;
            while (offset < n) {
                size_t chunk = n - offset;
                tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, buf + offset, chunk);
                esp_err_t err = tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0, pdMS_TO_TICKS(100));
                if (err == ESP_OK) {
                    offset += chunk;
                } else {
                    // Host not reading — drop and move on
                    break;
                }
            }
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Initializing USB CDC for SUMP");

    // Install TinyUSB driver
    const tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));

    // Initialize CDC ACM with RX callback
    tinyusb_config_cdcacm_t acm_cfg = {
        .cdc_port = TINYUSB_CDC_ACM_0,
        .callback_rx = &cdc_rx_callback,
        .callback_rx_wanted_char = NULL,
        .callback_line_state_changed = NULL,
        .callback_line_coding_changed = NULL,
    };
    ESP_ERROR_CHECK(tinyusb_cdcacm_init(&acm_cfg));

    // Create stream-buffer I/O
    ESP_ERROR_CHECK(sump_io_create(IO_RX_SIZE, IO_TX_SIZE, &io));

    // Start CDC TX drain task
    xTaskCreate(cdc_tx_task, "cdc_tx", 4096, NULL, 6, NULL);

    // Configure default logic capture pins
    int data_gpios[LOGIC_CAPTURE_MAX_CHANNELS] = {
        CONFIG_LOGIC_CAPTURE_GPIO_D0,
        CONFIG_LOGIC_CAPTURE_GPIO_D1,
        CONFIG_LOGIC_CAPTURE_GPIO_D2,
        CONFIG_LOGIC_CAPTURE_GPIO_D3,
        CONFIG_LOGIC_CAPTURE_GPIO_D4,
        CONFIG_LOGIC_CAPTURE_GPIO_D5,
        CONFIG_LOGIC_CAPTURE_GPIO_D6,
        CONFIG_LOGIC_CAPTURE_GPIO_D7,
        -1, -1, -1, -1, -1, -1, -1, -1,
    };

    logic_capture_config_t capture_defaults = {
        .sample_rate_hz = CONFIG_LOGIC_CAPTURE_SAMPLE_RATE_HZ,
        .enable_gpio = CONFIG_LOGIC_CAPTURE_ENABLE_GPIO,
#if CONFIG_LOGIC_CAPTURE_ENABLE_ACTIVE_LOW
        .enable_active_low = true,
#else
        .enable_active_low = false,
#endif
        .buf_size = 16 * 1024,
    };
    memcpy(capture_defaults.data_gpio, data_gpios, sizeof(data_gpios));

    size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    ESP_LOGI(TAG, "Free PSRAM: %u bytes", (unsigned)free_psram);

    sump_config_t sump_cfg = {
        .io = &io,
        .capture_defaults = capture_defaults,
        .max_sample_rate_hz = 80000000,
        .sample_memory_bytes = free_psram,
        .device_name = "esp-perfetto-logic",
        .task_stack_size = 16384,
    };

    sump_handle_t sump;
    ESP_ERROR_CHECK(sump_init(&sump_cfg, &sump));

    ESP_LOGI(TAG, "SUMP handler started on USB CDC, logs on UART console");
}
