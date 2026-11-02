#ifndef UART_BRIDGE_H
#define UART_BRIDGE_H

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

esp_err_t uart_bridge_init(void);
int uart_bridge_read(uint8_t *buf, size_t max_len, uint32_t timeout_ms);
int uart_bridge_write(const uint8_t *data, size_t len);

#endif /* UART_BRIDGE_H */
