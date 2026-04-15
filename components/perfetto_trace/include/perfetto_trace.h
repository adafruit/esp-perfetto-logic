#pragma once

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "sump_io.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct perfetto_trace *perfetto_trace_handle_t;

typedef struct {
    sump_io_t *io;
    uint32_t channel_count;
    uint32_t sample_rate_hz;
} perfetto_trace_config_t;

/**
 * @brief Initialize Perfetto trace encoder
 */
esp_err_t perfetto_trace_init(const perfetto_trace_config_t *config, perfetto_trace_handle_t *handle);

/**
 * @brief Emit track descriptors and initial state (call before feeding data)
 */
void perfetto_trace_emit_descriptors(perfetto_trace_handle_t handle);

/**
 * @brief Feed captured sample data and emit Perfetto trace events for changes
 *
 * @param handle Trace handle
 * @param data Raw sample data from logic_capture_read
 * @param size Size of data in bytes
 */
void perfetto_trace_feed(perfetto_trace_handle_t handle, const uint8_t *data, size_t size);

/**
 * @brief Emit an end-of-stream sentinel (empty Trace.packet: 0x0A 0x00)
 *
 * Call after all data has been fed. The host can detect this two-byte
 * sequence to know the trace is complete without relying on a timeout.
 */
void perfetto_trace_emit_end(perfetto_trace_handle_t handle);

/**
 * @brief Free resources
 */
void perfetto_trace_deinit(perfetto_trace_handle_t handle);

#ifdef __cplusplus
}
#endif
