# 引脚分配表 (Pinout)

> 最后更新: 2026-09-05 | 主控: 微雪 ESP32-S3 (OPI Octal Flash, 32MB)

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
| 1 | ENC_FL_A | 左前编码器 A 相 |
| 2 | ENC_FL_B | 左前编码器 B 相 |
| 3 | ENC_RL_A | 左后编码器 A 相 |
| 38 | ENC_RL_B | 左后编码器 B 相 |
| **41** | **ENC_FR_A** | 右前编码器 A 相 |
| **42** | **ENC_FR_B** | 右前编码器 B 相 |
| 39 | ENC_RR_A | 右后编码器 A 相 |
| 40 | ENC_RR_B | 右后编码器 B 相 |
| **17** | **IMU_SDA** | MPU-6050 I2C 数据 |
| **18** | **IMU_SCL** | MPU-6050 I2C 时钟 |
| **21** | **IMU_INT** | MPU-6050 中断 (预留) |
| 43 | UART0_TX | 日志输出 (保留) |
| 44 | UART0_RX | 日志输入 (保留) |
| 19/20 | USB D-/D+ | USB 烧录/供电 (保留) |

> ⚠️ GPIO 26~37 被 OPI (Octal) Flash 占用, **不能**用作编码器输入等外设功能。
> - 右前 FR 原接 35/36 → flash 失联, 触发 `TG1WDT_SYS_RST` 并 OTA 回滚, 改到 41/42
> - 左后 RL 原 A 相接 37 (同为 flash 引脚) → 始终读不到脉冲, 改到 GPIO 3
> **物理走线需同步挪线, 否则该路不会读到脉冲。**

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

## 编码器 (霍尔正交, 13 线 / 减速比 1:20 → PPR=260)

编码器 A/B 接四路驱动板上的 E# 排针, 再经驱动板转接到 ESP32-S3。轮子顺序与 `motor_id_t`
(FL, RL, FR, RR) 一致。驱动板 E1~E4 与物理轮子的对应关系**尚未实测**, 需手转单个轮子看
`/encoder/data` 哪个 `counts[i]` 在动再校正。

| 编码器 | A 相 | B 相 | 说明 |
|---|---|---|---|
| 左前 FL | GPIO 1 | GPIO 2 | |
| 左后 RL | GPIO 3 | GPIO 38 | ⚠️ 原 A=37 为 OPI flash 引脚, 已改到 GPIO 3 |
| 右前 FR | GPIO 41 | GPIO 42 | ⚠️ 原 35/36 与 OPI flash 冲突, 已改线 |
| 右后 RR | GPIO 39 | GPIO 40 | |

## 剩余可用 GPIO

0, 22, 23, 24, 25, 45, 46, 47, 48
(0 为 strapping 引脚慎用输出; 其余可做 ADC/普通 IO。编码器已占用 1,2,3,38,39,40,41,42)

> 26~37 已被 OPI flash 占用, 不可再用。
