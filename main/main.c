#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "sump.h"
#include "sump_io.h"

static const char *TAG = "main";

#define SUMP_UART_NUM       UART_NUM_1
#define SUMP_UART_BAUD      115200
#define SUMP_UART_TX_GPIO   43
#define SUMP_UART_RX_GPIO   44
#define SUMP_UART_BUF_SIZE  1024

#define IO_RX_SIZE          256
#define IO_TX_SIZE          (32 * 1024)

typedef struct {
    sump_io_t *io;
    uart_port_t uart_num;
} uart_transport_ctx_t;

// Task: read from UART, push into sump_io rx stream
static void uart_rx_task(void *arg)
{
    uart_transport_ctx_t *ctx = (uart_transport_ctx_t *)arg;
    uint8_t buf[64];

    while (1) {
        int len = uart_read_bytes(ctx->uart_num, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (len > 0) {
            xStreamBufferSend(ctx->io->rx, buf, len, portMAX_DELAY);
        }
    }
}

// Task: drain sump_io tx stream, write to UART
static void uart_tx_task(void *arg)
{
    uart_transport_ctx_t *ctx = (uart_transport_ctx_t *)arg;
    uint8_t buf[256];

    while (1) {
        size_t n = xStreamBufferReceive(ctx->io->tx, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (n > 0) {
            uart_write_bytes(ctx->uart_num, buf, n);
        }
    }
}

void app_main(void)
{
    // Configure UART for SUMP communication (separate from console)
    uart_config_t uart_cfg = {
        .baud_rate = SUMP_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    ESP_ERROR_CHECK(uart_param_config(SUMP_UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(SUMP_UART_NUM, SUMP_UART_TX_GPIO, SUMP_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(SUMP_UART_NUM, SUMP_UART_BUF_SIZE,
                                        SUMP_UART_BUF_SIZE, 0, NULL, 0));

    // Create stream-buffer I/O
    sump_io_t io;
    ESP_ERROR_CHECK(sump_io_create(IO_RX_SIZE, IO_TX_SIZE, &io));

    // Start UART transport tasks
    static uart_transport_ctx_t transport_ctx;
    transport_ctx.io = &io;
    transport_ctx.uart_num = SUMP_UART_NUM;

    xTaskCreate(uart_rx_task, "uart_rx", 2048, &transport_ctx, 6, NULL);
    xTaskCreate(uart_tx_task, "uart_tx", 2048, &transport_ctx, 6, NULL);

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

    sump_config_t sump_cfg = {
        .io = &io,
        .capture_defaults = capture_defaults,
        .max_sample_rate_hz = CONFIG_LOGIC_CAPTURE_SAMPLE_RATE_HZ,
        .sample_memory_bytes = 64 * 1024,
        .device_name = "esp-perfetto-logic",
        .task_stack_size = 8192,
    };

    sump_handle_t sump;
    ESP_ERROR_CHECK(sump_init(&sump_cfg, &sump));

    ESP_LOGI(TAG, "SUMP handler started, waiting for commands on UART%d", SUMP_UART_NUM);
}
