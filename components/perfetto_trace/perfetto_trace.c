#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdlib.h>
#include "perfetto_trace.h"
#include "esp_check.h"

static const char *TAG = "perfetto_trace";

struct perfetto_trace {
    sump_io_t *io;
    uint32_t channel_count;
    uint32_t sample_rate_hz;
    uint64_t ns_per_sample;
    uint64_t sample_idx;
    uint16_t prev_sample;
    bool first_sample;
};

// ---------------------------------------------------------------------------
// Minimal hand-rolled protobuf encoder for Perfetto trace format
// ---------------------------------------------------------------------------

static int pb_varint(uint8_t *buf, uint64_t val)
{
    int n = 0;
    do {
        buf[n] = val & 0x7f;
        val >>= 7;
        if (val) buf[n] |= 0x80;
        n++;
    } while (val);
    return n;
}

static int pb_tag(uint8_t *buf, uint32_t field, uint32_t wire_type)
{
    return pb_varint(buf, ((uint64_t)field << 3) | wire_type);
}

static int pb_field_varint(uint8_t *buf, uint32_t field, uint64_t val)
{
    int n = pb_tag(buf, field, 0);
    n += pb_varint(buf + n, val);
    return n;
}

static int pb_field_len(uint8_t *buf, uint32_t field, const void *data, size_t len)
{
    int n = pb_tag(buf, field, 2);
    n += pb_varint(buf + n, len);
    if (data) {
        memcpy(buf + n, data, len);
    }
    return n + len;
}

static int pb_field_string(uint8_t *buf, uint32_t field, const char *s)
{
    return pb_field_len(buf, field, s, strlen(s));
}

// Write a TracePacket wrapped inside Trace.packet (field 1, LEN)
static void emit_packet(perfetto_trace_handle_t h, const uint8_t *pkt, int pkt_len)
{
    uint8_t hdr[12];
    int n = pb_tag(hdr, 1, 2);             // Trace.packet = field 1
    n += pb_varint(hdr + n, pkt_len);
    sump_io_write(h->io, hdr, n, portMAX_DELAY);
    sump_io_write(h->io, pkt, pkt_len, portMAX_DELAY);
}

// Emit a TrackDescriptor defining a counter track for one channel
static void emit_track_descriptor(perfetto_trace_handle_t h, uint32_t channel, const char *name)
{
    uint8_t td[128];
    int td_len = 0;
    td_len += pb_field_varint(td + td_len, 1, channel + 1);       // uuid
    td_len += pb_field_string(td + td_len, 2, name);              // name
    td_len += pb_field_len(td + td_len, 8, NULL, 0);              // counter (empty CounterDescriptor)

    uint8_t pkt[192];
    int pkt_len = 0;
    pkt_len += pb_field_varint(pkt + pkt_len, 10, 1);             // trusted_packet_sequence_id
    pkt_len += pb_field_varint(pkt + pkt_len, 13, 1);             // SEQ_INCREMENTAL_STATE_CLEARED
    pkt_len += pb_field_len(pkt + pkt_len, 60, td, td_len);       // track_descriptor

    emit_packet(h, pkt, pkt_len);
}

// Emit a counter event for a single channel at a given timestamp
static void emit_counter_event(perfetto_trace_handle_t h, uint32_t channel, uint64_t timestamp_ns, int value)
{
    uint8_t te[32];
    int te_len = 0;
    te_len += pb_field_varint(te + te_len, 9, 4);                 // type = TYPE_COUNTER
    te_len += pb_field_varint(te + te_len, 11, channel + 1);      // track_uuid
    te_len += pb_field_varint(te + te_len, 30, value);             // counter_value

    uint8_t pkt[64];
    int pkt_len = 0;
    pkt_len += pb_field_varint(pkt + pkt_len, 8, timestamp_ns);   // timestamp
    pkt_len += pb_field_varint(pkt + pkt_len, 10, 1);             // trusted_packet_sequence_id
    pkt_len += pb_field_len(pkt + pkt_len, 11, te, te_len);       // track_event

    emit_packet(h, pkt, pkt_len);
}

// ---------------------------------------------------------------------------

esp_err_t perfetto_trace_init(const perfetto_trace_config_t *config, perfetto_trace_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config && out_handle, ESP_ERR_INVALID_ARG, TAG, "null argument");
    ESP_RETURN_ON_FALSE(config->io, ESP_ERR_INVALID_ARG, TAG, "null io");
    ESP_RETURN_ON_FALSE(config->sample_rate_hz > 0, ESP_ERR_INVALID_ARG, TAG, "zero sample rate");

    struct perfetto_trace *h = calloc(1, sizeof(struct perfetto_trace));
    ESP_RETURN_ON_FALSE(h, ESP_ERR_NO_MEM, TAG, "no memory");

    h->io = config->io;
    h->channel_count = config->channel_count;
    h->sample_rate_hz = config->sample_rate_hz;
    h->ns_per_sample = 1000000000ULL / config->sample_rate_hz;
    h->sample_idx = 0;
    h->prev_sample = 0;
    h->first_sample = true;

    *out_handle = h;
    return ESP_OK;
}

void perfetto_trace_emit_descriptors(perfetto_trace_handle_t h)
{
    if (!h) return;

    for (uint32_t ch = 0; ch < h->channel_count; ch++) {
        char name[16];
        snprintf(name, sizeof(name), "D%" PRIu32, ch);
        emit_track_descriptor(h, ch, name);
    }
}

static void emit_initial_values(perfetto_trace_handle_t h, uint16_t sample)
{
    for (uint32_t ch = 0; ch < h->channel_count; ch++) {
        emit_counter_event(h, ch, 0, (sample >> ch) & 1);
    }
    h->prev_sample = sample;
    h->first_sample = false;
}

void perfetto_trace_feed(perfetto_trace_handle_t h, const uint8_t *data, size_t size)
{
    if (!h || !data || size == 0) return;

    uint32_t ch_count = h->channel_count;

    if (h->first_sample) {
        uint16_t first;
        if (ch_count > 8) {
            first = ((const uint16_t *)data)[0];
        } else if (ch_count == 8) {
            first = data[0];
        } else {
            first = data[0] & ((1 << ch_count) - 1);
        }
        emit_initial_values(h, first);
    }

    if (ch_count > 8) {
        // 16-bit samples, one per two bytes
        const uint16_t *samples = (const uint16_t *)data;
        size_t count = size / 2;
        for (size_t i = 0; i < count; i++) {
            uint16_t sample = samples[i];
            uint16_t changed = sample ^ h->prev_sample;
            if (changed) {
                uint64_t ts = h->sample_idx * h->ns_per_sample;
                for (uint32_t ch = 0; ch < ch_count; ch++) {
                    if (changed & (1 << ch)) {
                        emit_counter_event(h, ch, ts, (sample >> ch) & 1);
                    }
                }
                h->prev_sample = sample;
            }
            h->sample_idx++;
        }
    } else if (ch_count == 8) {
        // 8-bit samples, one per byte
        for (size_t i = 0; i < size; i++) {
            uint8_t sample = data[i];
            uint8_t changed = sample ^ (uint8_t)h->prev_sample;
            if (changed) {
                uint64_t ts = h->sample_idx * h->ns_per_sample;
                for (uint32_t ch = 0; ch < ch_count; ch++) {
                    if (changed & (1 << ch)) {
                        emit_counter_event(h, ch, ts, (sample >> ch) & 1);
                    }
                }
                h->prev_sample = sample;
            }
            h->sample_idx++;
        }
    } else {
        // Sub-byte packing: 1, 2, or 4 channels
        // PARLIO packs multiple samples per byte in LSB-first order
        uint32_t samples_per_byte = 8 / ch_count;
        uint8_t sample_mask = (1 << ch_count) - 1;

        for (size_t i = 0; i < size; i++) {
            uint8_t byte = data[i];
            for (uint32_t s = 0; s < samples_per_byte; s++) {
                uint8_t sample = byte & sample_mask;
                uint8_t changed = sample ^ (uint8_t)h->prev_sample;
                if (changed) {
                    uint64_t ts = h->sample_idx * h->ns_per_sample;
                    for (uint32_t ch = 0; ch < ch_count; ch++) {
                        if (changed & (1 << ch)) {
                            emit_counter_event(h, ch, ts, (sample >> ch) & 1);
                        }
                    }
                    h->prev_sample = sample;
                }
                h->sample_idx++;
                byte >>= ch_count;
            }
        }
    }
}

void perfetto_trace_emit_end(perfetto_trace_handle_t h)
{
    if (!h) return;

    // Emit final value for each channel so Perfetto draws traces to the end
    uint64_t ts = h->sample_idx * h->ns_per_sample;
    for (uint32_t ch = 0; ch < h->channel_count; ch++) {
        emit_counter_event(h, ch, ts, (h->prev_sample >> ch) & 1);
    }

    // Empty Trace.packet: field 1, wire type 2 (LEN), length 0
    static const uint8_t sentinel[2] = {0x0A, 0x00};
    sump_io_write(h->io, sentinel, sizeof(sentinel), portMAX_DELAY);

    ESP_LOGI(TAG, "trace_feed processed %" PRIu64 " samples", h->sample_idx);
}

void perfetto_trace_deinit(perfetto_trace_handle_t handle)
{
    free(handle);
}
