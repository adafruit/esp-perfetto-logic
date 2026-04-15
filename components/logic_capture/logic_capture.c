#include <string.h>
#include "logic_capture.h"
#include "driver/parlio_rx.h"
#include "esp_heap_caps.h"
#include "esp_check.h"
#include "esp_clk_tree.h"
#include "hal/cache_hal.h"
#include "hal/cache_ll.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static const char *TAG = "logic_capture";

#define DEFAULT_BUF_SIZE    (16 * 1024)
#define RECV_QUEUE_DEPTH    8
#define PARLIO_QUEUE_DEPTH  10

typedef struct {
    const uint8_t *data;
    size_t size;
} recv_data_t;

struct logic_capture {
    parlio_rx_unit_handle_t rx_unit;
    parlio_rx_delimiter_handle_t delimiter;
    uint8_t *dma_buf;
    size_t dma_buf_size;
    QueueHandle_t recv_queue;
    uint32_t sample_rate_hz;
    uint32_t channel_count;
    bool use_enable_pin;
    bool running;
};

static bool on_partial_recv(parlio_rx_unit_handle_t rx_unit, const parlio_rx_event_data_t *edata, void *user_data)
{
    logic_capture_handle_t handle = (logic_capture_handle_t)user_data;
    recv_data_t item = {
        .data = edata->data,
        .size = edata->recv_bytes,
    };
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(handle->recv_queue, &item, &woken);
    return woken == pdTRUE;
}

esp_err_t logic_capture_init(const logic_capture_config_t *config, logic_capture_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config && out_handle, ESP_ERR_INVALID_ARG, TAG, "null argument");

    // Find highest used channel
    int max_chan = -1;
    for (int i = LOGIC_CAPTURE_MAX_CHANNELS - 1; i >= 0; i--) {
        if (config->data_gpio[i] >= 0) {
            max_chan = i;
            break;
        }
    }
    ESP_RETURN_ON_FALSE(max_chan >= 0, ESP_ERR_INVALID_ARG, TAG, "no data GPIOs specified");

    // Data width must be power of 2
    uint32_t data_width = 1;
    while (data_width <= (uint32_t)max_chan) {
        data_width <<= 1;
    }

    esp_err_t ret = ESP_OK;
    struct logic_capture *handle = calloc(1, sizeof(struct logic_capture));
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "no memory for handle");

    handle->channel_count = data_width;
    handle->use_enable_pin = (config->enable_gpio >= 0);

    // Allocate DMA buffer — prefer PSRAM for large captures, fall back to internal
    size_t buf_size = config->buf_size ? config->buf_size : DEFAULT_BUF_SIZE;
    uint32_t ext_alignment = cache_hal_get_cache_line_size(CACHE_LL_LEVEL_EXT_MEM, CACHE_TYPE_DATA);
    uint32_t int_alignment = cache_hal_get_cache_line_size(CACHE_LL_LEVEL_INT_MEM, CACHE_TYPE_DATA);
    uint32_t alignment = ext_alignment > int_alignment ? ext_alignment : int_alignment;
    if (alignment < 4) alignment = 4;
    buf_size &= ~(alignment - 1);
    handle->dma_buf = heap_caps_aligned_calloc(alignment, 1, buf_size,
                                                MALLOC_CAP_DMA | MALLOC_CAP_SPIRAM);
    if (!handle->dma_buf) {
        // Fall back to internal SRAM
        handle->dma_buf = heap_caps_aligned_calloc(alignment, 1, buf_size,
                                                    MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    }
    ESP_GOTO_ON_FALSE(handle->dma_buf, ESP_ERR_NO_MEM, err, TAG, "no memory for DMA buffer");
    handle->dma_buf_size = buf_size;

    // Determine sample rate
    uint32_t src_freq_hz = 0;
    esp_clk_tree_src_get_freq_hz(PARLIO_CLK_SRC_DEFAULT, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &src_freq_hz);
    uint32_t sample_rate = config->sample_rate_hz ? config->sample_rate_hz : src_freq_hz;
    if (sample_rate > src_freq_hz) {
        sample_rate = src_freq_hz;
    }
    handle->sample_rate_hz = sample_rate;

    // Configure PARLIO RX unit
    parlio_rx_unit_config_t rx_cfg = {
        .trans_queue_depth = PARLIO_QUEUE_DEPTH,
        .max_recv_size = buf_size,
        .data_width = data_width,
        .clk_src = PARLIO_CLK_SRC_DEFAULT,
        .exp_clk_freq_hz = sample_rate,
        .clk_in_gpio_num = GPIO_NUM_NC,
        .clk_out_gpio_num = GPIO_NUM_NC,
        .valid_gpio_num = handle->use_enable_pin ? config->enable_gpio : GPIO_NUM_NC,
        .flags.clk_gate_en = false,
    };
    memcpy(rx_cfg.data_gpio_nums, config->data_gpio, sizeof(rx_cfg.data_gpio_nums));

    ESP_GOTO_ON_ERROR(parlio_new_rx_unit(&rx_cfg, &handle->rx_unit), err, TAG, "failed to create RX unit");

    // eof_data_len controls the chunk size for partial receive callbacks.
    // Keep it within the 16-bit hardware limit (max 65535), independent of
    // the total DMA buffer size.
    size_t eof_len = buf_size < 65535 ? buf_size : 65535;
    // Align down to a power-of-2 friendly size
    if (eof_len > 16384) eof_len = 16384;

    // Create delimiter
    if (handle->use_enable_pin) {
        // Level delimiter: capture while enable pin is active
        parlio_rx_level_delimiter_config_t level_cfg = {
            .valid_sig_line_id = data_width, // First line above the data lines
            .sample_edge = PARLIO_SAMPLE_EDGE_POS,
            .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
            .eof_data_len = eof_len,
            .timeout_ticks = 0,
            .flags.active_low_en = config->enable_active_low,
        };
        ESP_GOTO_ON_ERROR(parlio_new_rx_level_delimiter(&level_cfg, &handle->delimiter),
                          err, TAG, "failed to create level delimiter");
    } else {
        // Soft delimiter: continuous capture, no enable signal
        parlio_rx_soft_delimiter_config_t soft_cfg = {
            .sample_edge = PARLIO_SAMPLE_EDGE_POS,
            .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
            .eof_data_len = eof_len,
            .timeout_ticks = 0,
        };
        ESP_GOTO_ON_ERROR(parlio_new_rx_soft_delimiter(&soft_cfg, &handle->delimiter),
                          err, TAG, "failed to create soft delimiter");
    }

    // Register callbacks
    parlio_rx_event_callbacks_t cbs = {
        .on_partial_receive = on_partial_recv,
    };
    ESP_GOTO_ON_ERROR(parlio_rx_unit_register_event_callbacks(handle->rx_unit, &cbs, handle),
                      err, TAG, "failed to register callbacks");

    // Create receive queue
    handle->recv_queue = xQueueCreate(RECV_QUEUE_DEPTH, sizeof(recv_data_t));
    ESP_GOTO_ON_FALSE(handle->recv_queue, ESP_ERR_NO_MEM, err, TAG, "no memory for recv queue");

    *out_handle = handle;
    return ESP_OK;

err:
    logic_capture_deinit(handle);
    return ret;
}

esp_err_t logic_capture_start(logic_capture_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "null handle");
    ESP_RETURN_ON_FALSE(!handle->running, ESP_ERR_INVALID_STATE, TAG, "already running");

    xQueueReset(handle->recv_queue);

    ESP_RETURN_ON_ERROR(parlio_rx_unit_enable(handle->rx_unit, true), TAG, "failed to enable RX unit");

    if (!handle->use_enable_pin) {
        ESP_RETURN_ON_ERROR(parlio_rx_soft_delimiter_start_stop(handle->rx_unit, handle->delimiter, true),
                            TAG, "failed to start soft delimiter");
    }

    parlio_receive_config_t recv_cfg = {
        .delimiter = handle->delimiter,
        .flags.partial_rx_en = true,
    };
    ESP_RETURN_ON_ERROR(parlio_rx_unit_receive(handle->rx_unit, handle->dma_buf, handle->dma_buf_size, &recv_cfg),
                        TAG, "failed to start receive");

    handle->running = true;
    return ESP_OK;
}

esp_err_t logic_capture_read(logic_capture_handle_t handle, const uint8_t **data, size_t *size, int timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle && data && size, ESP_ERR_INVALID_ARG, TAG, "null argument");

    TickType_t ticks = (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    recv_data_t item;
    if (xQueueReceive(handle->recv_queue, &item, ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    *data = item.data;
    *size = item.size;
    return ESP_OK;
}

esp_err_t logic_capture_stop(logic_capture_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "null handle");
    if (!handle->running) return ESP_OK;

    if (!handle->use_enable_pin) {
        parlio_rx_soft_delimiter_start_stop(handle->rx_unit, handle->delimiter, false);
    }
    parlio_rx_unit_disable(handle->rx_unit);
    handle->running = false;
    return ESP_OK;
}

esp_err_t logic_capture_deinit(logic_capture_handle_t handle)
{
    if (!handle) return ESP_OK;

    if (handle->running) {
        logic_capture_stop(handle);
    }
    if (handle->delimiter) {
        parlio_del_rx_delimiter(handle->delimiter);
    }
    if (handle->rx_unit) {
        parlio_del_rx_unit(handle->rx_unit);
    }
    if (handle->recv_queue) {
        vQueueDelete(handle->recv_queue);
    }
    if (handle->dma_buf) {
        free(handle->dma_buf);
    }
    free(handle);
    return ESP_OK;
}

uint32_t logic_capture_get_sample_rate(logic_capture_handle_t handle)
{
    return handle ? handle->sample_rate_hz : 0;
}

uint32_t logic_capture_get_channel_count(logic_capture_handle_t handle)
{
    return handle ? handle->channel_count : 0;
}
