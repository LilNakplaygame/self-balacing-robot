#include "uart_bridge.h"
#include "app_config.h"
#include "esp_log.h"
#include "driver/uart.h"

static const char *TAG = "UART_BRIDGE";

esp_err_t uart_bridge_init(void)
{
    const uart_config_t uart_config = {
        .baud_rate = BRIDGE_UART_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(BRIDGE_UART_NUM, BRIDGE_UART_BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(BRIDGE_UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(BRIDGE_UART_NUM, BRIDGE_UART_TX_PIN, BRIDGE_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "UART2 initialized: Baudrate %d, TX=GPIO%d, RX=GPIO%d",
             BRIDGE_UART_BAUDRATE, BRIDGE_UART_TX_PIN, BRIDGE_UART_RX_PIN);
    return ESP_OK;
}

int uart_bridge_read(uint8_t *buf, size_t max_len, uint32_t timeout_ms)
{
    return uart_read_bytes(BRIDGE_UART_NUM, buf, max_len, pdMS_TO_TICKS(timeout_ms));
}

int uart_bridge_write(const uint8_t *data, size_t len)
{
    return uart_write_bytes(BRIDGE_UART_NUM, (const char *)data, len);
}
