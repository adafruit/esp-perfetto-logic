#pragma once

#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    StreamBufferHandle_t rx;  // host -> device (commands)
    StreamBufferHandle_t tx;  // device -> host (data)
} sump_io_t;

/**
 * @brief Create a sump_io with internally allocated stream buffers
 *
 * @param rx_size Size of the RX (command) buffer in bytes
 * @param tx_size Size of the TX (data) buffer in bytes
 * @param[out] io Populated I/O handle
 * @return ESP_OK on success
 */
esp_err_t sump_io_create(size_t rx_size, size_t tx_size, sump_io_t *io);

/**
 * @brief Free stream buffers created by sump_io_create
 */
void sump_io_destroy(sump_io_t *io);

// Convenience wrappers

static inline size_t sump_io_read(sump_io_t *io, void *buf, size_t len, TickType_t timeout)
{
    return xStreamBufferReceive(io->rx, buf, len, timeout);
}

static inline size_t sump_io_write(sump_io_t *io, const void *data, size_t len, TickType_t timeout)
{
    return xStreamBufferSend(io->tx, data, len, timeout);
}

static inline void sump_io_reset_tx(sump_io_t *io)
{
    xStreamBufferReset(io->tx);
}

#ifdef __cplusplus
}
#endif
