#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>
#include "driver/gpio.h"
#include "driver/uart.h"

/* ========================================================================== */
/*                           CẤU HÌNH MẠNG WI-FI                              */
/* ========================================================================== */
/* Thay đổi tên và mật khẩu Wi-Fi của Router nhà bạn tại đây */
#define CONFIG_WIFI_SSID            "câ"
#define CONFIG_WIFI_PASS            "24042006"

/* ========================================================================== */
/*                         CẤU HÌNH TCP SERVER TRÊN PC                        */
/* ========================================================================== */
/* IP của máy tính đang chạy script Python dashboard.py */
#define CONFIG_PC_SERVER_IP         "10.176.131.37"
#define CONFIG_PC_SERVER_PORT       12346

/* ========================================================================== */
/*                      CẤU HÌNH UART NỐI VỚI STM32                           */
/* ========================================================================== */
#define BRIDGE_UART_NUM             UART_NUM_2
#define BRIDGE_UART_BAUDRATE        115200

/* Sơ đồ nối dây với STM32F103:
 * ESP32 GPIO17 (TX2) ---> STM32 PA10 (USART1 RX)
 * ESP32 GPIO16 (RX2) <--- STM32 PA9  (USART1 TX)
 * ESP32 GND          <---> STM32 GND
 */
#define BRIDGE_UART_TX_PIN          GPIO_NUM_17
#define BRIDGE_UART_RX_PIN          GPIO_NUM_16
#define BRIDGE_UART_BUF_SIZE        1024

/* Buffer Sizes */
#define TCP_RX_BUF_SIZE             256
#define TCP_TX_BUF_SIZE             512

#endif /* APP_CONFIG_H */
