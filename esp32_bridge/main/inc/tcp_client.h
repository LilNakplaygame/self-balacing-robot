#ifndef TCP_CLIENT_H
#define TCP_CLIENT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t tcp_client_start(void);
bool tcp_client_is_connected(void);
int tcp_client_send(const uint8_t *data, size_t len);

#endif /* TCP_CLIENT_H */
