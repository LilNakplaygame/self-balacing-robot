# Cau hinh CubeMX va firmware hien tai

`xe_can_bang.ioc` mo bang STM32CubeMX 6.15 (ban tich hop trong STM32CubeIDE
1.19.0 tren may nay), MCU STM32F103C8T6, HSE 8 MHz, SYSCLK 72 MHz.

| Chuc nang | Cau hinh |
| --- | --- |
| PWM ENA / ENB | PB8 / PB9, TIM4 CH3 / CH4, PSC 71, ARR 999, 1 kHz |
| L298N IN1 / IN2 / IN3 / IN4 | PB12 / PB13 / PB14 / PB15, output push-pull |
| Encoder trai | PA0 / PA1, TIM2 TI12, ARR 65535, input pull-up, filter 6 |
| Encoder phai | PA6 / PA7, TIM3 TI12, ARR 65535, input pull-up, filter 6 |
| MPU9250 | PB6 SCL / PB7 SDA, I2C1 400 kHz, dia chi 7 bit |
| I2C1 RX DMA | DMA1 Channel7, normal, byte, memory increment, very high priority |
| UART ESP32 | PA9 TX / PA10 RX, USART1 115200, 8N1 |
| Timer dieu khien | TIM1, PSC 71, ARR 4999, 200 Hz |
| LED | PC13, active low, khoi tao HIGH |
| Debug | SWD PA13 / PA14; JTAG tat |

USART1 IRQ priority 5; TIM1_UP, I2C1_EV, I2C1_ER va DMA1_Channel7 priority 6.
SysTick/PendSV priority 15. Chan INT MPU9250 (PB5) hien tat trong code nen khong
duoc gan trong `.ioc`. Neu doi `CONTROL_LOOP_FREQ_HZ` thanh 500, can doi ARR
TIM1 trong `.ioc` thanh 1999.

## Phan ung dung duoc quan ly bang code C

FreeRTOS dang dung native API (`xTaskCreate`, `vTaskStartScheduler`) va
`Core/Inc/FreeRTOSConfig.h`, heap_4 8192 byte, tick 1000 Hz. No khong duoc
chuyen sang CMSIS-RTOS trong `.ioc`: CubeMX tich hop nay chi cong khai
CMSIS v1/v2 cho dong F1. Hai task BalanceTask/TelemetryTask van duoc tao trong
`main.c`.

PID, cutoff, gioi han PWM, dao chieu motor, Fusion va goi UART `$PID`/`$ACC`
la logic ung dung trong C, khong phai tham so CubeMX.

## Sinh lai code

File `.ioc` da dong bo cau hinh ngoai vi, nhung khong phai ban sao cua toan
bo ung dung C. Khong Generate Code truc tiep len ban dang chay: mot so ham
MX_TIMx/MX_I2C1 va MSP hien duoc viet tay, co the bi ghi de hoac trung dinh
nghia khi CubeMX sinh lai. Hay generate vao ban sao rieng, doi chieu va hop
nhat cac ham khoi tao; bao toan FreeRTOSConfig, cac task, IRQ handlers va
driver tuy chinh. `KeepUserCode=true` chi bao ve cac khoi USER CODE.

Thay doi `.ioc` khong doi firmware tren board; chi build va nap code C moi
thay doi cau hinh dang chay.
