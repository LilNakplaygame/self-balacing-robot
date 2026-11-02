# Self-Balancing Robot (Xe Tự Cân Bằng 2 Bánh)

Hệ thống robot xe hai bánh tự cân bằng hoàn chỉnh, bao gồm 3 thành phần chính:
1. **xe_can_bang**: Firmware điều khiển nhúng trên vi điều khiển STM32F103C8T6 chạy FreeRTOS.
2. **esp32_bridge**: Firmware cầu nối truyền thông không dây (Wi-Fi STA / TCP Client) trên ESP32 giao tiếp UART với STM32.
3. **dashboard**: Ứng dụng giao diện người dùng (Python) hiển thị đồ thị telemetry thời gian thực và cấu hình thông số PID.

---

## Cấu Trúc Thư Mục

```text
self-balacing-robot/
├── xe_can_bang/          # STM32CubeIDE Project (STM32F103C8T6 + FreeRTOS)
│   ├── Core/             # Mã nguồn điều khiển PID, Sensor Fusion, Driver
│   ├── Drivers/          # STM32 HAL Driver & CMSIS
│   └── Middlewares/      # FreeRTOS Kernel
├── esp32_bridge/         # ESP-IDF Project (ESP32 Cầu nối Wi-Fi/UART)
│   ├── main/             # Wi-Fi STA, TCP Client, UART Bridge
│   └── CMakeLists.txt
├── dashboard/            # Python GUI Dashboard & PID Tuning Tool
│   ├── dashboard.py      # Script chính
│   ├── pid_presets.json  # Bộ lưu trữ thông số PID mẫu
│   └── run_dashboard.bat # Batch script khởi chạy nhanh trên Windows
├── .gitignore            # Loại trừ build artifacts (Debug, build, __pycache__)
└── README.md
```

---

## 1. STM32 Firmware (`xe_can_bang`)
- **MCU**: STM32F103C8T6 (Blue Pill), Clock 72MHz.
- **Hệ điều hành**: FreeRTOS.
- **Cảm biến IMU**: MPU9250 kết hợp thuật toán Fusion (Madgwick/Mahony) để ước lượng góc nghiêng (Pitch/Roll).
- **Driver Động cơ**: L298N điều khiển cặp động cơ JGB37-520 có Encoder quang/từ.
- **Vòng lặp điều khiển (Control Loop)**: 200Hz (chu kỳ 5ms) điều khiển cân bằng góc kép và vận tốc.

### Sơ đồ Pinout STM32:
| Ngoại vi / Tín hiệu | Chân STM32 | Chức năng |
| :--- | :--- | :--- |
| **I2C1 SCL** | PB6 | MPU9250 SCL (kèm DMA RX) |
| **I2C1 SDA** | PB7 | MPU9250 SDA (kèm DMA RX) |
| **Motor 1 PWM (ENA)** | PB8 | TIM4_CH3 (PWM Điều tốc) |
| **Motor 2 PWM (ENB)** | PB9 | TIM4_CH4 (PWM Điều tốc) |
| **Motor 1 Direction** | PB12, PB13 | IN1, IN2 (Chiều quay Động cơ 1) |
| **Motor 2 Direction** | PB14, PB15 | IN3, IN4 (Chiều quay Động cơ 2) |
| **Encoder 1** | PA0, PA1 | TIM2 CH1/CH2 (Đếm xung bánh trái) |
| **Encoder 2** | PA6, PA7 | TIM3 CH1/CH2 (Đếm xung bánh phải) |
| **USART1 TX** | PA9 | Truyền dữ liệu sang ESP32 RX2 |
| **USART1 RX** | PA10 | Nhận lệnh từ ESP32 TX2 |
| **LED Trạng thái** | PC13 | Đèn báo Heartbeat |

---

## 2. ESP32 Wireless Bridge (`esp32_bridge`)
- **Nền tảng**: ESP-IDF (CMake).
- **Chức năng**:
  - Kết nối vào mạng Wi-Fi nội bộ dạng STA (Station).
  - Khởi tạo TCP Socket Client kết nối đến TCP Server trên máy tính (Dashboard).
  - Đóng vai trò cầu nối 2 chiều (Bidirectional Bridge) giữa UART2 và TCP Socket với baudrate 115200bps.

### Sơ đồ kết nối ESP32 ↔ STM32:
- **ESP32 GPIO17 (TX2)** ➔ **STM32 PA10 (USART1 RX)**
- **ESP32 GPIO16 (RX2)** ➔ **STM32 PA9 (USART1 TX)**
- **Chung GND** giữa STM32, ESP32 và nguồn cấp.

---

## 3. Python Dashboard (`dashboard`)
- **Ngôn ngữ**: Python 3.
- **Tính năng**:
  - Mở TCP Server nhận luồng dữ liệu telemetry tốc độ cao từ ESP32.
  - Vẽ đồ thị góc nghiêng, tốc độ động cơ, sai số PID theo thời gian thực.
  - Gửi lệnh cập nhật thông số Kp, Ki, Kd tức thời xuống robot mà không cần nạp lại code.
  - Lưu và tải cấu hình PID từ file `pid_presets.json`.

---

## Hướng Dẫn Cài Đặt & Sử Dụng

### Bước 1: Nạp Code STM32
1. Mở thư mục `xe_can_bang` bằng **STM32CubeIDE**.
2. Build project (`Project -> Build Project`).
3. Dùng ST-Link nạp firmware vào STM32F103C8T6.

### Bước 2: Cấu hình & Nạp Code ESP32
1. Vào file `esp32_bridge/main/inc/app_config.h`, cập nhật lại SSID/Password Wi-Fi và địa chỉ IP của máy tính chạy Dashboard:
   ```c
   #define CONFIG_WIFI_SSID        "YOUR_WIFI_SSID"
   #define CONFIG_WIFI_PASS        "YOUR_WIFI_PASSWORD"
   #define CONFIG_PC_SERVER_IP     "YOUR_PC_IP_ADDRESS"
   #define CONFIG_PC_SERVER_PORT   12346
   ```
2. Dùng ESP-IDF build và nạp:
   ```bash
   cd esp32_bridge
   idf.py build
   idf.py -p COMx flash monitor
   ```

### Bước 3: Chạy Dashboard
1. Cài đặt các thư viện cần thiết:
   ```bash
   pip install matplotlib numpy
   ```
2. Khởi chạy bằng script:
   ```bash
   cd dashboard
   run_dashboard.bat
   ```
   hoặc:
   ```bash
   python dashboard.py
   ```
