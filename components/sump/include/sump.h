#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "sump_io.h"
#include "logic_capture.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SUMP_OUTPUT_FORMAT_RAW      0x00
#define SUMP_OUTPUT_FORMAT_PERFETTO 0x01

typedef struct sump *sump_handle_t;

typedef struct {
    sump_io_t *io;
    logic_capture_config_t capture_defaults;
    uint32_t max_sample_rate_hz;     ///< Reported in metadata
    uint32_t sample_memory_bytes;    ///< Reported in metadata
    const char *device_name;         ///< Reported in metadata (NULL = default)
    size_t task_stack_size;          ///< Stack size for SUMP task (0 = 4096)
    int task_priority;               ///< Task priority (0 = default 5)
} sump_config_t;

/**
 * @brief Initialize SUMP handler and start its task
 *
 * The task runs a command loop: reads SUMP commands from io->rx,
 * configures the logic capture accordingly, and writes sample data
 * (or Perfetto trace) to io->tx.
 *
 * @param config Configuration
 * @param[out] handle Returned handle
 * @return ESP_OK on success
 */
esp_err_t sump_init(const sump_config_t *config, sump_handle_t *handle);

/**
 * @brief Stop and free the SUMP handler
 */
esp_err_t sump_deinit(sump_handle_t handle);

#ifdef __cplusplus
}
#endif
