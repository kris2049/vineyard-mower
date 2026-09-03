# Vineyard 葡萄园割草机器人 — 下位机固件项目

> 本文件由 Windows 端 Hermes 生成, 用于把项目状态转交给 Mac 上的 Codex。如有更新请保持同步。

## 项目一句话

ESP32-S3 四驱小车下位机固件 (vineyard_fw): 负责电机控制 + MPU-6050 IMU 采集 + WiFi HTTP 遥控/配网。上位机(电脑, 未来跑 ROS)通过 HTTP 控制。最终目标: 视觉+IMU+RTK+LiDAR SLAM 葡萄园自主割草。

## 常用命令 (macOS)

```bash
# 环境 (首次需先装 ESP-IDF, 见下方"环境搭建")
. ~/esp/esp-idf/export.sh
cd vineyard_fw

# 编译
idf.py build

# 烧录 (Mac 上串口一般是 /dev/cu.usbserial-xxx 或 /dev/cu.wchusbserialxxx)
ls /dev/cu.*          # 先找串口
idf.py -p /dev/cu.usbserial-XXX flash

# 擦除 flash (换 WiFi 默认配置时必须, 否则 NVS 旧配置优先)
idf.py -p /dev/cu.usbserial-XXX erase-flash

# 看日志
idf.py -p /dev/cu.usbserial-XXX monitor
```

## 硬件与接线 (全部确认可用)

| 部件 | 说明 |
|---|---|
| 主控 | 微雪 ESP32-S3 (双核 240MHz, 16MB PSRAM) |
| IMU | MPU-6050 (GY-521), I2C 地址 0x68, **SDA=GPIO17, SCL=GPIO18**, INT=GPIO21(预留) |
| 电机 | TB6612FNG 四通道单板, 20kHz PWM 10bit, 引脚见 docs/pinout.md |
| WiFi | STA 连 CMCC-1813 (gy05961813), 或任意路由器; AP 热点 Vineyard_BEEC@192.168.4.1 |
| 电源 | 12V 锂电池 (USB 线不供电, 拔 USB 芯片不会重启) |

**IMU 安装方向**: 模块旋转 90° 安装。固件已做坐标转换 `mpu6050_to_body()`(车头=传感器+Y, 左=-X, 上=+Z), `/imu/data` 输出**车体系**(x前 y左 z上, ROS REP-103 一致)。不要重复转换。

## HTTP 接口 (小车 IP 由路由器分配, 查 /status 或路由器后台)

| 接口 | 功能 |
|---|---|
| `GET /` | Web 遥控页 (方向+调速+WiFi Manager) |
| `GET /cmd?act=up\|down\|left\|right\|stop&spd=N` | 电机控制 |
| `GET /stop` | 紧急停止 |
| `GET /status` | JSON: ssid/ip/rssi/imu(0x68 sda=17 scl=18) |
| `GET /imu` | IMU 监控页 (20Hz, 人工地平线水平仪) |
| `GET /imu/data` | JSON 六轴数据 (车体系) |
| `GET /scan` + `POST /connect` | WiFi 扫描/配网 (存 NVS) |

**WiFi 配网不烧录**: 手机连热点 Vineyard_BEEC(开放) → http://192.168.4.1 → WiFi Manager。STA 连不上时热点也在(APSTA 常开)。

## 固件结构 (vineyard_fw/main/)

```
vineyard_fw.c   入口: motor_init → wifi_ctrl_init → i2c_scan_run → mpu6050_init
motor.c/h       4路电机差速 (注意 inverted 问题见下)
wifi_ctrl.c     WiFi STA+AP、HTTP 服务器、全部 handler
i2c_scan.c/h    启动时自动扫描 I2C 找 MPU-6050 (结果存 g_imu_addr/sda/scl)
mpu6050.c/h     驱动: init(唤醒+量程±2g/±250dps) + read + to_body(坐标转换)
index.html      遥控页 (内嵌)
imu.html        IMU 监控页 (内嵌, 20Hz 轮询 /imu/data)
```

**内嵌页面改动后必须重新编译烧录; 浏览器测试要 Ctrl+F5 强刷。**

## 已知问题 (待修)

1. `vineyard_controller.py` (根目录) 走 **TCP 8888**, 与固件 **HTTP** 协议不匹配, 连不上。修法: 改成 HTTP 请求或删掉
2. `motor.c` 的 `inverted` 数组 (FL=true, FR=true) 与日志 "FL/RL=false FR/RR=true" 及注释("右侧电机镜像")矛盾 — 需上电实测哪几路反转后统一
3. sdkconfig flash 写 2MB, 实际 32MB OPI flash — 警告无害, 不管

## 编码规则 (项目约定)

- 代码注释中文, 变量名英文
- 电机测试前确认 PWM 参数防堵转; 改 GPIO 必须更新 docs/pinout.md
- 新算法先 Python 仿真验证再移植 ESP32
- 烧录前确认串口号; 状态类信息优先暴露成 HTTP JSON 接口(串口日志时序难抓)

## 环境搭建 (macOS, 首次)

```bash
# 1. ESP-IDF v6.0.2 (与 Windows 端同版本, 保证 sdkconfig 兼容)
mkdir -p ~/esp && cd ~/esp
git clone -b v6.0.2 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32s3
. ./export.sh

# 2. CH343 串口驱动: macOS 新版通常内置, 若 /dev/cu.wchusbserial 不出现需装 WCH 驱动
# 3. 板子插 USB 后确认: ls /dev/cu.*
```

注意: ESP-IDF 安装需要 Python 3.x, install.sh 会自动建 venv。若 export.sh 报 python 相关错误, 参照 ESP-IDF 官方 get-started 文档。

## 进度与待办

见 docs/PROGRESS.md (2026-08-24 更新)。当前里程碑: IMU 驱动+坐标转换+监控页完成。下一步: 姿态解算(互补滤波, Python 仿真→移植→/attitude 接口), 然后修 controller.py 和 motor inverted。

## 文档索引

- docs/pinout.md — GPIO 全表
- docs/PROGRESS.md — 进度/已知问题/下一步
