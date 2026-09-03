# 引脚分配表 (Pinout)

> 最后更新: 2026-08-24 | 主控: 微雪 ESP32-S3

## GPIO 占用总览

| GPIO | 功能 | 说明 |
|---|---|---|
| 4 | MOTOR_STBY | TB6612 使能 |
| 5 | RL_IN1 | 左后轮 (通道A) |
| 6 | RL_IN2 | 左后轮 (通道A) |
| 7 | RL_PWM | 左后轮 (通道A) |
| 8 | FL_IN1 | 左前轮 (通道B) |
| 9 | FL_IN2 | 左前轮 (通道B) |
| 10 | FL_PWM | 左前轮 (通道B) |
| 11 | FR_IN1 | 右前轮 (通道C) |
| 12 | FR_IN2 | 右前轮 (通道C) |
| 13 | FR_PWM | 右前轮 (通道C) |
| 14 | RR_IN1 | 右后轮 (通道D) |
| 15 | RR_IN2 | 右后轮 (通道D) |
| 16 | RR_PWM | 右后轮 (通道D) |
| **17** | **IMU_SDA** | MPU-6050 I2C 数据 |
| **18** | **IMU_SCL** | MPU-6050 I2C 时钟 |
| **21** | **IMU_INT** | MPU-6050 中断 (预留) |
| 43 | UART0_TX | 日志输出 (保留) |
| 44 | UART0_RX | 日志输入 (保留) |
| 19/20 | USB D-/D+ | USB 烧录/供电 (保留) |

## 电机驱动 (TB6612, 四通道单板)

| TB6612 | ESP32-S3 GPIO |
|---|---|
| AIN1/AIN2/PWMA | 5 / 6 / 7 (左后) |
| BIN1/BIN2/PWMB | 8 / 9 / 10 (左前) |
| CIN1/CIN2/PWMC | 11 / 12 / 13 (右前) |
| DIN1/DIN2/PWMD | 14 / 15 / 16 (右后) |
| STBY | 4 |
| VM / VCC / GND | 12V / 5V / GND |

## IMU (GY-521 / MPU-6050)

| GY-521 | ESP32-S3 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SCL | GPIO 18 |
| SDA | GPIO 17 |
| AD0 | GND (I2C 地址 0x68) |
| INT | GPIO 21 (可选, 预留) |
| XCL / XDA | 悬空 |

> GY-521 板载 4.7kΩ I2C 上拉,无需外接。传感器朝向:丝印朝上时 X 向右、Y 向下、Z 垂直向上。

## 剩余可用 GPIO

0, 1, 2, 3, 35, 36, 37, 38, 39, 40, 41, 42
(0 为 strapping 引脚慎用输出; 35~42 兼 ADC 输入, 可做电池电压检测)
