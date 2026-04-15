#include <string.h>
#include "sump.h"
#include "sump_io.h"
#include "logic_capture.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "perfetto_trace.h"

static const char *TAG = "sump";

// SUMP short commands
#define CMD_RESET       0x00
#define CMD_RUN         0x01
#define CMD_ID          0x02
#define CMD_METADATA    0x04
#define CMD_SET_FORMAT  0x05
#define CMD_XON         0x11
#define CMD_XOFF        0x13

// SUMP long commands (5 bytes)
#define CMD_SET_DIVIDER         0x80
#define CMD_SET_READ_DELAY      0x81
#define CMD_SET_FLAGS           0x82
#define CMD_SET_PIN_MAP         0x83
#define CMD_SET_ENABLE_PIN      0x84
#define CMD_SET_READ_COUNT_EXT  0x85
#define CMD_SET_TRIG_MASK_0     0xC0
#define CMD_SET_TRIG_VAL_0      0xC1
#define CMD_SET_TRIG_CFG_0      0xC2

// Flags register bits
#define FLAG_DEMUX              (1 << 0)
#define FLAG_NOISE_FILTER       (1 << 1)
#define FLAG_DISABLE_GROUP1     (1 << 2)
#define FLAG_DISABLE_GROUP2     (1 << 3)
#define FLAG_DISABLE_GROUP3     (1 << 4)
#define FLAG_DISABLE_GROUP4     (1 << 5)
#define FLAG_CLOCK_EXTERNAL     (1 << 6)
#define FLAG_INVERT_EXT_CLOCK   (1 << 7)
#define FLAG_RLE                (1 << 8)

#define DEFAULT_DEVICE_NAME     "esp-perfetto-logic"
#define DEFAULT_STACK_SIZE      4096
#define DEFAULT_TASK_PRIORITY   5

struct sump {
    sump_io_t *io;
    logic_capture_config_t capture_cfg;
    logic_capture_handle_t capture;

    // SUMP state
    uint32_t divider;
    uint32_t read_count;    // in samples (already multiplied by 4)
    uint32_t delay_count;   // in samples (already multiplied by 4)
    uint32_t flags;
    uint32_t trigger_mask[4];
    uint32_t trigger_values[4];
    uint32_t trigger_config[4];
    uint8_t  output_format;

    // Device info for metadata
    uint32_t max_sample_rate_hz;
    uint32_t sample_memory_bytes;
    const char *device_name;

    TaskHandle_t task;
    bool running;
};

// Read exactly `len` bytes from rx, blocking
static bool read_bytes(sump_handle_t h, void *buf, size_t len)
{
    uint8_t *p = (uint8_t *)buf;
    size_t remaining = len;
    while (remaining > 0) {
        size_t got = sump_io_read(h->io, p, remaining, portMAX_DELAY);
        if (got == 0) return false;
        p += got;
        remaining -= got;
    }
    return true;
}

static void send_id(sump_handle_t h)
{
    // Response is "1ALS" — SUMP device ID, sent as 4 bytes
    const uint8_t id[4] = {'1', 'A', 'L', 'S'};
    sump_io_write(h->io, id, 4, portMAX_DELAY);
}

static void send_metadata_string(sump_handle_t h, uint8_t key, const char *str)
{
    sump_io_write(h->io, &key, 1, portMAX_DELAY);
    sump_io_write(h->io, str, strlen(str) + 1, portMAX_DELAY);
}

static void send_metadata_uint32(sump_handle_t h, uint8_t key, uint32_t val)
{
    uint8_t buf[5];
    buf[0] = key;
    // Big-endian
    buf[1] = (val >> 24) & 0xFF;
    buf[2] = (val >> 16) & 0xFF;
    buf[3] = (val >> 8) & 0xFF;
    buf[4] = val & 0xFF;
    sump_io_write(h->io, buf, 5, portMAX_DELAY);
}

static void send_metadata_uint8(sump_handle_t h, uint8_t key, uint8_t val)
{
    uint8_t buf[2] = {key, val};
    sump_io_write(h->io, buf, 2, portMAX_DELAY);
}

static void send_metadata(sump_handle_t h)
{
    send_metadata_string(h, 0x01, h->device_name);
    send_metadata_string(h, 0x03, "0.1");  // firmware version

    send_metadata_uint32(h, 0x20, LOGIC_CAPTURE_MAX_CHANNELS);
    send_metadata_uint32(h, 0x21, h->sample_memory_bytes);
    send_metadata_uint32(h, 0x23, h->max_sample_rate_hz);
    send_metadata_uint32(h, 0x24, 2);  // protocol version

    // Custom metadata
    send_metadata_string(h, 0x04, "sump,perfetto");
    send_metadata_string(h, 0x05, "0x85:ext_read_count,0x83:pin_map,0x84:enable_pin,0x05:set_format");
    send_metadata_uint8(h, 0x42, h->output_format);

    // End of metadata
    uint8_t end = 0x00;
    sump_io_write(h->io, &end, 1, portMAX_DELAY);
}

static uint32_t get_sample_rate(sump_handle_t h)
{
    if (h->divider == 0) return h->max_sample_rate_hz;
    return h->max_sample_rate_hz / (h->divider + 1);
}

// Compute the PARLIO data_width from the current pin config (power-of-2 rounding)
static uint32_t get_data_width(sump_handle_t h)
{
    int max_chan = -1;
    for (int i = LOGIC_CAPTURE_MAX_CHANNELS - 1; i >= 0; i--) {
        if (h->capture_cfg.data_gpio[i] >= 0) {
            max_chan = i;
            break;
        }
    }
    if (max_chan < 0) return 8;
    uint32_t width = 1;
    while (width <= (uint32_t)max_chan) {
        width <<= 1;
    }
    return width;
}

// Convert sample count to byte count for a given data_width
static inline size_t samples_to_bytes(size_t samples, uint32_t data_width)
{
    if (data_width > 8) return samples * 2;
    if (data_width == 8) return samples;
    // Sub-byte packing: multiple samples per byte
    return (samples * data_width + 7) / 8;
}

// Convert byte count to sample count for a given data_width
static inline size_t bytes_to_samples(size_t bytes, uint32_t data_width)
{
    if (data_width > 8) return bytes / 2;
    if (data_width == 8) return bytes;
    return bytes * (8 / data_width);
}

static void apply_config(sump_handle_t h)
{
    h->capture_cfg.sample_rate_hz = get_sample_rate(h);
}

// Set up capture config with a large PSRAM DMA buffer.
// DMA writes directly to PSRAM — no memcpy needed.
static void prepare_capture_buf(sump_handle_t h)
{
    uint32_t read_count = h->read_count > 0 ? h->read_count : 1024;
    uint32_t data_width = get_data_width(h);
    size_t max_bytes = samples_to_bytes(read_count, data_width);

    size_t free_psram = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    size_t buf_size = max_bytes < free_psram ? max_bytes : free_psram;

    if (buf_size < 16 * 1024) {
        buf_size = 16 * 1024;
    }

    h->capture_cfg.buf_size = buf_size;
    ESP_LOGI(TAG, "DMA buffer: %u bytes in PSRAM (data_width=%" PRIu32 ")",
             (unsigned)buf_size, data_width);
}

static void do_capture_sump(sump_handle_t h)
{
    apply_config(h);
    prepare_capture_buf(h);

    if (logic_capture_init(&h->capture_cfg, &h->capture) != ESP_OK) {
        ESP_LOGE(TAG, "failed to init capture");
        return;
    }

    uint32_t channels = logic_capture_get_channel_count(h->capture);
    uint32_t read_count = h->read_count > 0 ? h->read_count : 1024;
    size_t total_bytes = samples_to_bytes(read_count, channels);

    if (logic_capture_start(h->capture) != ESP_OK) {
        ESP_LOGE(TAG, "failed to start capture");
        logic_capture_deinit(h->capture);
        h->capture = NULL;
        return;
    }

    size_t bytes_sent = 0;
    while (bytes_sent < total_bytes) {
        const uint8_t *data;
        size_t size;
        if (logic_capture_read(h->capture, &data, &size, 1000) != ESP_OK) {
            continue;
        }

        size_t to_send = size;
        if (bytes_sent + to_send > total_bytes) {
            to_send = total_bytes - bytes_sent;
        }

        sump_io_write(h->io, data, to_send, portMAX_DELAY);
        bytes_sent += to_send;
    }

    logic_capture_stop(h->capture);
    logic_capture_deinit(h->capture);
    h->capture = NULL;

    ESP_LOGI(TAG, "sent %u bytes (%" PRIu32 " samples, %" PRIu32 " channels)",
             (unsigned)bytes_sent, read_count, channels);
}

static void do_capture_perfetto(sump_handle_t h)
{
    ESP_LOGI(TAG, "perfetto: apply_config");
    apply_config(h);
    ESP_LOGI(TAG, "perfetto: prepare_capture_buf");
    prepare_capture_buf(h);

    ESP_LOGI(TAG, "perfetto: logic_capture_init");
    if (logic_capture_init(&h->capture_cfg, &h->capture) != ESP_OK) {
        ESP_LOGE(TAG, "failed to init capture");
        return;
    }

    uint32_t channels = logic_capture_get_channel_count(h->capture);
    uint32_t actual_rate = logic_capture_get_sample_rate(h->capture);
    ESP_LOGI(TAG, "perfetto: channels=%" PRIu32 " rate=%" PRIu32,
             channels, actual_rate);

    perfetto_trace_config_t pt_cfg = {
        .io = h->io,
        .channel_count = channels,
        .sample_rate_hz = actual_rate,
    };
    perfetto_trace_handle_t pt;
    ESP_LOGI(TAG, "perfetto: perfetto_trace_init");
    if (perfetto_trace_init(&pt_cfg, &pt) != ESP_OK) {
        ESP_LOGE(TAG, "failed to init perfetto trace");
        logic_capture_deinit(h->capture);
        h->capture = NULL;
        return;
    }

    ESP_LOGI(TAG, "perfetto: emit_descriptors");
    perfetto_trace_emit_descriptors(pt);

    ESP_LOGI(TAG, "perfetto: logic_capture_start");
    if (logic_capture_start(h->capture) != ESP_OK) {
        ESP_LOGE(TAG, "failed to start capture");
        perfetto_trace_deinit(pt);
        logic_capture_deinit(h->capture);
        h->capture = NULL;
        return;
    }

    uint64_t bytes_fed = 0;
    uint64_t sample_limit = h->read_count > 0 ? h->read_count : UINT64_MAX;
    // Convert sample limit to byte limit (may be UINT64_MAX for unlimited)
    uint64_t byte_limit = (sample_limit == UINT64_MAX) ? UINT64_MAX
                          : samples_to_bytes(sample_limit, channels);

    ESP_LOGI(TAG, "perfetto: capture loop, sample_limit=%" PRIu64, sample_limit);
    while (bytes_fed < byte_limit) {
        const uint8_t *data;
        size_t size;
        if (logic_capture_read(h->capture, &data, &size, 1000) != ESP_OK) {
            continue;
        }
        if (bytes_fed == 0) {
            ESP_LOGI(TAG, "perfetto: first chunk, size=%u", (unsigned)size);
        }
        size_t to_feed = size;
        if (bytes_fed + to_feed > byte_limit) {
            to_feed = (size_t)(byte_limit - bytes_fed);
        }
        perfetto_trace_feed(pt, data, to_feed);
        bytes_fed += to_feed;
    }

    ESP_LOGI(TAG, "perfetto: capture done, stopping");
    logic_capture_stop(h->capture);
    perfetto_trace_emit_end(pt);
    perfetto_trace_deinit(pt);
    logic_capture_deinit(h->capture);
    h->capture = NULL;
}

static void handle_command(sump_handle_t h, uint8_t cmd)
{
    // Long commands: high bit set (0x80+) or 0xC0+ trigger commands
    if (cmd >= 0x80) {
        uint8_t data[4];
        if (!read_bytes(h, data, 4)) return;

        uint32_t val = data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24);

        switch (cmd) {
        case CMD_SET_DIVIDER:
            h->divider = val & 0x00FFFFFF;
            ESP_LOGI(TAG, "set divider: %" PRIu32 " -> %" PRIu32 " Hz",
                     h->divider, get_sample_rate(h));
            break;
        case CMD_SET_READ_DELAY:
            h->read_count = ((val & 0xFFFF) + 1) * 4;
            h->delay_count = (((val >> 16) & 0xFFFF) + 1) * 4;
            ESP_LOGI(TAG, "read_count=%" PRIu32 " delay_count=%" PRIu32,
                     h->read_count, h->delay_count);
            break;
        case CMD_SET_FLAGS:
            h->flags = val;
            ESP_LOGI(TAG, "flags: 0x%04" PRIx32, h->flags);
            break;
        case CMD_SET_PIN_MAP: {
            uint8_t channel = data[0];
            uint8_t gpio = data[1];
            if (channel < LOGIC_CAPTURE_MAX_CHANNELS) {
                h->capture_cfg.data_gpio[channel] = (gpio == 0xFF) ? -1 : (int)gpio;
                ESP_LOGI(TAG, "pin map: ch%d -> GPIO%d", channel,
                         h->capture_cfg.data_gpio[channel]);
            }
            break;
        }
        case CMD_SET_READ_COUNT_EXT:
            h->read_count = val;
            ESP_LOGI(TAG, "extended read_count=%" PRIu32, h->read_count);
            break;
        case CMD_SET_ENABLE_PIN: {
            uint8_t gpio = data[0];
            uint8_t pin_flags = data[1];
            h->capture_cfg.enable_gpio = (gpio == 0xFF) ? -1 : (int)gpio;
            h->capture_cfg.enable_active_low = (pin_flags & 1) != 0;
            ESP_LOGI(TAG, "enable pin: GPIO%d, active %s",
                     (int)h->capture_cfg.enable_gpio,
                     h->capture_cfg.enable_active_low ? "low" : "high");
            break;
        }
        default:
            // Trigger commands: 0xC0-0xCF
            if ((cmd & 0xF0) == 0xC0) {
                uint8_t stage = (cmd >> 2) & 0x03;
                uint8_t type = cmd & 0x03;
                switch (type) {
                case 0: h->trigger_mask[stage] = val; break;
                case 1: h->trigger_values[stage] = val; break;
                case 2: h->trigger_config[stage] = val; break;
                }
                ESP_LOGI(TAG, "trigger stage %d type %d = 0x%08" PRIx32,
                         stage, type, val);
            }
            break;
        }
        return;
    }

    // Short commands
    switch (cmd) {
    case CMD_RESET:
        ESP_LOGI(TAG, "reset");
        if (h->capture) {
            logic_capture_stop(h->capture);
            logic_capture_deinit(h->capture);
            h->capture = NULL;
        }
        // Reset state
        h->divider = 0;
        h->read_count = 0;
        h->delay_count = 0;
        h->flags = 0;
        h->output_format = SUMP_OUTPUT_FORMAT_RAW;
        memset(h->trigger_mask, 0, sizeof(h->trigger_mask));
        memset(h->trigger_values, 0, sizeof(h->trigger_values));
        memset(h->trigger_config, 0, sizeof(h->trigger_config));
        sump_io_reset_tx(h->io);
        break;

    case CMD_ID:
        send_id(h);
        break;

    case CMD_METADATA:
        send_metadata(h);
        break;

    case CMD_SET_FORMAT: {
        // Short command + 1 data byte
        uint8_t fmt;
        if (read_bytes(h, &fmt, 1)) {
            h->output_format = fmt;
            ESP_LOGI(TAG, "output format: %s",
                     fmt == SUMP_OUTPUT_FORMAT_PERFETTO ? "perfetto" : "sump");
        }
        break;
    }

    case CMD_RUN:
        ESP_LOGI(TAG, "run (format=%s)",
                 h->output_format == SUMP_OUTPUT_FORMAT_PERFETTO ? "perfetto" : "sump");
        if (h->output_format == SUMP_OUTPUT_FORMAT_PERFETTO) {
            do_capture_perfetto(h);
        } else {
            do_capture_sump(h);
        }
        break;

    case CMD_XON:
    case CMD_XOFF:
        // Flow control — not needed with stream buffers
        break;

    default:
        ESP_LOGW(TAG, "unknown command: 0x%02x", cmd);
        break;
    }
}

static void sump_task(void *arg)
{
    sump_handle_t h = (sump_handle_t)arg;
    ESP_LOGI(TAG, "task started");

    while (h->running) {
        uint8_t cmd;
        size_t got = sump_io_read(h->io, &cmd, 1, pdMS_TO_TICKS(100));
        if (got == 0) continue;
        handle_command(h, cmd);
    }

    ESP_LOGI(TAG, "task exiting");
    vTaskDelete(NULL);
}

esp_err_t sump_init(const sump_config_t *config, sump_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config && out_handle, ESP_ERR_INVALID_ARG, TAG, "null argument");
    ESP_RETURN_ON_FALSE(config->io, ESP_ERR_INVALID_ARG, TAG, "null io");

    struct sump *h = calloc(1, sizeof(struct sump));
    ESP_RETURN_ON_FALSE(h, ESP_ERR_NO_MEM, TAG, "no memory");

    h->io = config->io;
    h->capture_cfg = config->capture_defaults;
    h->max_sample_rate_hz = config->max_sample_rate_hz;
    h->sample_memory_bytes = config->sample_memory_bytes;
    h->device_name = config->device_name ? config->device_name : DEFAULT_DEVICE_NAME;
    h->output_format = SUMP_OUTPUT_FORMAT_RAW;

    size_t stack = config->task_stack_size ? config->task_stack_size : DEFAULT_STACK_SIZE;
    int prio = config->task_priority ? config->task_priority : DEFAULT_TASK_PRIORITY;

    h->running = true;
    BaseType_t ret = xTaskCreate(sump_task, "sump", stack, h, prio, &h->task);
    if (ret != pdPASS) {
        free(h);
        return ESP_ERR_NO_MEM;
    }

    *out_handle = h;
    return ESP_OK;
}

esp_err_t sump_deinit(sump_handle_t handle)
{
    if (!handle) return ESP_OK;

    handle->running = false;
    // Task will exit on next loop iteration
    vTaskDelay(pdMS_TO_TICKS(200));

    if (handle->capture) {
        logic_capture_stop(handle->capture);
        logic_capture_deinit(handle->capture);
    }
    free(handle);
    return ESP_OK;
}
