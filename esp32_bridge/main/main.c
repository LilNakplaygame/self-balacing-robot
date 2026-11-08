#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app_config.h"
#include "wifi_sta.h"
#include "uart_bridge.h"
#include "tcp_client.h"

static const char *TAG = "MAIN_BRIDGE";

/**
 * @brief Task đọc log Telemetry từ STM32 qua UART và đẩy thẳng lên PC qua TCP Socket.
 */
static void uart_rx_to_tcp_task(void *pvParameters)
{
    (void)pvParameters;
    uint8_t buffer[BRIDGE_UART_BUF_SIZE];
    TickType_t last_report = xTaskGetTickCount();
    unsigned long rx_bytes = 0;
    unsigned long tx_bytes = 0;
    unsigned long rx_errors = 0;
    bool sample_logged = false;

    ESP_LOGI(TAG, "UART -> TCP Bridge Task started.");

    for (;;)
    {
        /* Đọc dữ liệu từ STM32 với timeout 20ms */
        int len = uart_bridge_read(buffer, sizeof(buffer) - 1, 20);
        if (len > 0)
        {
            buffer[len] = '\0';
            rx_bytes += (unsigned long)len;
            if (!sample_logged)
            {
                ESP_LOGI(TAG, "UART RX sample (%d bytes): %.*s", len,
                         len < 96 ? len : 96, (const char *)buffer);
                sample_logged = true;
            }

            /* Nếu TCP socket đang kết nối, gửi dữ liệu lên PC */
            if (tcp_client_is_connected())
            {
                int sent = tcp_client_send(buffer, (size_t)len);
                if (sent > 0)
                {
                    tx_bytes += (unsigned long)sent;
                }
            }
        }
        else if (len < 0)
        {
            rx_errors++;
        }

        TickType_t now = xTaskGetTickCount();
        if ((TickType_t)(now - last_report) >= pdMS_TO_TICKS(5000))
        {
            ESP_LOGI(TAG, "Bridge last 5s: UART_RX=%lu bytes, TCP_TX=%lu bytes, UART_errors=%lu, TCP=%s",
                     rx_bytes, tx_bytes, rx_errors,
                     tcp_client_is_connected() ? "connected" : "disconnected");
            rx_bytes = tx_bytes = rx_errors = 0;
            sample_logged = false;
            last_report = now;
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== ESP32 WIRELESS GATEWAY FOR XE CAN BANG ===");

    /* 1. Khởi tạo NVS Flash */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* 2. Khởi tạo UART nối STM32 (Baudrate 115200, TX=GPIO17, RX=GPIO16) */
    ESP_ERROR_CHECK(uart_bridge_init());

    /* 3. Tạo Task đọc UART -> TCP */
    xTaskCreatePinnedToCore(uart_rx_to_tcp_task, "uart_rx_task", 4096, NULL, 4, NULL, 1);

    /* 4. Khởi tạo kết nối Wi-Fi Station */
    ESP_LOGI(TAG, "Connecting to Wi-Fi...");
    if (wifi_sta_init() != ESP_OK)
    {
        ESP_LOGE(TAG, "Wi-Fi connection failed!");
        return;
    }
    ESP_LOGI(TAG, "Wi-Fi connected successfully.");

    /* 5. Bắt đầu TCP Client kết nối lên PC Dashboard */
    ESP_ERROR_CHECK(tcp_client_start());
}
