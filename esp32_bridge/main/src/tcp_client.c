#include "tcp_client.h"
#include "app_config.h"
#include "uart_bridge.h"
#include "wifi_sta.h"

#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "TCP_CLIENT";
static int s_sock = -1;
static bool s_is_connected = false;
static SemaphoreHandle_t s_send_mutex = NULL;

bool tcp_client_is_connected(void)
{
    return s_is_connected;
}

int tcp_client_send(const uint8_t *data, size_t len)
{
    if (!s_is_connected || s_sock < 0 || data == NULL || len == 0)
    {
        return -1;
    }

    if (xSemaphoreTake(s_send_mutex, pdMS_TO_TICKS(100)) == pdTRUE)
    {
        int bytes_sent = send(s_sock, data, len, 0);
        xSemaphoreGive(s_send_mutex);
        if (bytes_sent < 0)
        {
            ESP_LOGW(TAG, "Socket send failed, errno=%d", errno);
            s_is_connected = false;
        }
        return bytes_sent;
    }
    return -1;
}

static void tcp_client_worker_task(void *pvParameters)
{
    uint8_t rx_buffer[TCP_RX_BUF_SIZE];
    struct sockaddr_in dest_addr;

    dest_addr.sin_addr.s_addr = inet_addr(CONFIG_PC_SERVER_IP);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(CONFIG_PC_SERVER_PORT);

    while (1)
    {
        /* Đợi Wi-Fi sẵn sàng trước khi kết nối */
        while (!wifi_sta_is_connected())
        {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }

        ESP_LOGI(TAG, "Connecting to PC Server %s:%d ...", CONFIG_PC_SERVER_IP, CONFIG_PC_SERVER_PORT);

        s_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
        if (s_sock < 0)
        {
            ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        /* Thiết lập timeout cho socket */
        struct timeval tv;
        tv.tv_sec = 2;
        tv.tv_usec = 0;
        setsockopt(s_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        int err = connect(s_sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        if (err != 0)
        {
            ESP_LOGW(TAG, "Socket connect failed (Server offline?). Retrying in 2s...");
            close(s_sock);
            s_sock = -1;
            s_is_connected = false;
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        ESP_LOGI(TAG, "Successfully connected to PC Dashboard Server!");
        s_is_connected = true;

        /* Luồng nhận dữ liệu điều khiển từ PC (F, B, S) và đẩy xuống STM32 */
        while (s_is_connected)
        {
            int len = recv(s_sock, rx_buffer, sizeof(rx_buffer) - 1, 0);
            if (len < 0)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    /* Timeout nhận bình thường, tiếp tục vòng lặp */
                    continue;
                }
                ESP_LOGW(TAG, "recv failed: errno %d", errno);
                break;
            }
            else if (len == 0)
            {
                ESP_LOGW(TAG, "PC Server closed connection.");
                break;
            }
            else
            {
                /* Gửi ngay byte lệnh xuống STM32 qua UART */
                uart_bridge_write(rx_buffer, (size_t)len);
                rx_buffer[len] = '\0';
                ESP_LOGI(TAG, "Command received from PC -> sent to STM32: %s", (char *)rx_buffer);
            }
        }

        /* Đóng socket và dọn dẹp khi ngắt kết nối */
        s_is_connected = false;
        if (s_sock >= 0)
        {
            close(s_sock);
            s_sock = -1;
        }
        ESP_LOGI(TAG, "Socket closed. Reconnecting in 2 seconds...");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

esp_err_t tcp_client_start(void)
{
    s_send_mutex = xSemaphoreCreateMutex();
    if (s_send_mutex == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    BaseType_t res = xTaskCreate(tcp_client_worker_task, "tcp_client_task", 4096, NULL, 5, NULL);
    return (res == pdPASS) ? ESP_OK : ESP_FAIL;
}
