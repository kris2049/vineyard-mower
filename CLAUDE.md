# Vineyard 葡萄园割草机器人 — 项目

> 本文件由 Windows 端 Hermes 生成, 用于把项目状态转交给 Mac 上的 Codex。如有更新请保持同步。

## 项目一句话

ESP32-S3 四驱小车下位机固件 (vineyard_fw): 负责电机控制 + MPU-6050 IMU 采集 + WiFi HTTP 遥控/配网。上位机(电脑, 未来跑 ROS)通过 HTTP 控制。最终目标: 视觉+IMU+RTK+LiDAR SLAM 葡萄园自主割草。

## 常用命令 (macOS)

```bash
# 环境 (首次需先装 ESP-IDF, 见下方"环境搭建")
. ~/esp/esp-idf/export.sh
cd firmware

# 编译
export IDF_SKIP_CHECK_SUBMODULES=1   # 本机 IDF 由 gitee+tarball 方式安装, 构建需要跳过子模块 git 检查
idf.py build

# 烧录 (Mac 上串口一般是 /dev/cu.usbserial-xxx 或 /dev/cu.wchusbserialxxx)
ls /dev/cu.*          # 先找串口
idf.py -p /dev/cu.usbserial-XXX flash

# 网络烧录 OTA (首次需 USB 引导一次, 之后不再插线)
tools/ota_flash.sh <小车IP>           # 默认上传 firmware/build/vineyard_fw.bin
# 手动等价: curl -sS -H 'Content-Type: application/octet-stream' \
#           --data-binary @firmware/build/vineyard_fw.bin http://<小车IP>/ota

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
| `GET /status` | JSON: ssid/ip/rssi/state(connected/connecting/failed/idle)/err/imu(0x68 sda=17 scl=18) |
| `GET /imu` | IMU 监控页 (含静态校准按钮 + Mahony 姿态) |
| `GET /imu/data` | JSON 六轴数据 (车体系) |
| `GET /imu/calib` | IMU 静态校准 (POST run/clear) |
| `GET /attitude` | Mahony 滤波后 roll/pitch/yaw (度, ?kp=&ki= 调参) |
| `GET /vel` | 轮速闭环设目标 (rps) |
| `GET /pid` | PID 控制台页 (无参=UI; ?kp=&ki=&ff= / ?json=1 = JSON) |
| `GET /encoder` | 编码器监控页 (PPR 1040, 四路就绪状态) |
| `GET /reboot` | 远程重启 |
| `GET /scan` + `POST /connect` | WiFi 扫描/配网; /connect 异步尝试, 页面轮询 /status 拿结果, **成功才写 NVS** |
| `GET /ota` | OTA 固件上传页 (内嵌 ota.html) |
| `POST /ota` | 上传固件 bin (原始 body), 校验通过后写入空闲 OTA 分区并自动重启 |

**网络烧录前提**: 分区表已改为 factory+ota_0+ota_1 (partitions.csv), 首次必须 USB 烧一次新分区表/bootloader; 之后 `idf.py build` → `./ota_flash.sh <IP>` 即可。开启 bootloader 回滚, 新固件启动失败会自动退回旧版, 不会变砖。

**状态 (2026-09-04)**: 网络 OTA 已实测通过 — ota_0/ota_1 交替刷写 + 回滚确认 (`OTA app (ota_x) marked valid: ESP_OK`) 均正常。当前 WiFi: CMCC-yesp @ 192.168.1.6。

**WiFi 配网不烧录**: 手机连热点 Vineyard_BEEC(开放) → http://192.168.4.1 → WiFi Manager。STA 连不上时热点也在(APSTA 常开)。

## 目录结构 (2026-09-06 重组)

```
firmware/   ESP-IDF 工程 (原 vineyard_fw): main/ + partitions.csv + sdkconfig.defaults
tools/      PC 侧工具: ota_flash.sh / capture_ota_boot.py / vineyard_controller.py / chassis_calc.py
hardware/   硬件照片 + chassis/ 新底盘设计 (DESIGN.md / BOM.csv / 布局与悬挂 SVG)
docs/       HANDOVER.md / PROGRESS.md / pinout.md
```

> 2026-11 起进入新底盘开发阶段 (旧车停止原型迭代):
> 4×24V 100W 行走电机 (80rpm/12.88N·m), 欧标 4040+2020 型材,
> 前轴整体摇摆梁 + 中央弹簧阻尼, 后轴固定三点支撑, PPS 电机筒。
> 详细设计见 hardware/chassis/DESIGN.md。

## 固件结构 (firmware/main/)

```
vineyard_fw.c   入口: motor_init → wifi_ctrl_init → i2c_scan_run → mpu6050_init → attitude_init → encoder_init → drive_init
motor.c/h       4路电机差速 (inverted 已实测确认: FL/FR=true, RL/RR=false)
wifi_ctrl.c     WiFi STA+AP、HTTP 服务器、全部 handler
i2c_scan.c/h    启动时自动扫描 I2C 找 MPU-6050 (结果存 g_imu_addr/sda/scl)
mpu6050.c/h     驱动: init(唤醒+量程±2g/±250dps) + read + to_body(坐标转换)
attitude.c/h    Mahony 互补滤波任务 (100Hz) + /attitude
drive.c/h       轮速闭环 PID (100Hz, PI+前馈) + /vel /pid
encoder.c/h     PCNT 四路编码器 (PPR 1040 NVS 持久化, 极性归一化)
ota.c/h         OTA 网络烧录: POST /ota 接收固件 + mark valid 回滚保护
index.html      遥控页 (内嵌)
imu.html        IMU 监控页 (内嵌, 20Hz 轮询 /imu/data)
ota.html        OTA 上传页 (内嵌)
encoder.html    编码器监控页 (内嵌)
pid.html        PID 控制台页 (内嵌, 20Hz)
partitions.csv  分区表: nvs/otadata/phy_init/factory/ota_0/ota_1 (32MB flash)
```

**内嵌页面改动后必须重新编译烧录; 浏览器测试要 Ctrl+F5 强刷。**

## 已知问题 (待修)

1. ~~vineyard_controller.py TCP 8888~~ → 2026-09-05 已重写为 tools/vineyard_controller.py (curses + HTTP, macOS/Linux)
2. ~~motor.c inverted 矛盾~~ → 2026-09-05 已实测确认 (FL=true RL=false FR=true RR=false), 注释/日志已统一
3. ~~sdkconfig flash 2MB~~ → 已改 32MB + OTA 分区表; 另 sdkconfig 不再纳入版本控制 (用 sdkconfig.defaults)

> 已知问题/进度以 docs/PROGRESS.md 为准, 本文件部分"进度与待办"已过时。

## 编码规则 (项目约定)

- 代码注释中文, 变量名英文
- 电机测试前确认 PWM 参数防堵转; 改 GPIO 必须更新 docs/pinout.md
- 新算法先 Python 仿真验证再移植 ESP32
- 烧录前确认串口号; 状态类信息优先暴露成 HTTP JSON 接口(串口日志时序难抓)

### WiFi 页面交互约定 (2026-09-04 踩坑后固化)

- 右上角网络按钮 = **查看详情**, 打开弹窗**禁止自动触发 /scan**; 扫描只由用户显式点 "Scan" 触发
- 固件 `/scan` **禁止无条件断开已连接 STA**: 已连接时直接扫描; 仅当 scan_start 返回占用错误(正处于连接/重试)才断开, 扫完立即恢复连接
- STA 掉线用 3s 低频重连 (wifi_reconnect_task), 禁止失败即无缝重连 (会打断 AP beacon, 导致热点搜不到/连不上)
- 手机连热点配网期间 (s_ap_client) 暂停 STA 自动重连, 配网完成后由 /connect 显式发起连接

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

## 本机环境状态 (2026-09-03, Mac Codex 已装好)

- ESP-IDF v6.0.2 位于 ~/esp/esp-idf (gitee 浅克隆 + codeload 逐个子模块 tarball 补齐, SHA 已校验)
- cmake/ninja 已装 (Homebrew); Python 3.14.7 venv 正常, 首次编译已验证通过
- ⚠️ 由于子模块无 git 元数据, 每次 `idf.py build` 前需 `export IDF_SKIP_CHECK_SUBMODULES=1` (已写入上方命令)
- 编译产物: vineyard_fw.bin 约 885KB (OTA 分区 2MB 余量 58%)

## 进度与待办

见 docs/PROGRESS.md (2026-08-24 更新)。当前里程碑: IMU 驱动+坐标转换+监控页完成。下一步: 姿态解算(互补滤波, Python 仿真→移植→/attitude 接口), 然后修 controller.py 和 motor inverted。

## 文档索引

- docs/pinout.md — GPIO 全表
- docs/PROGRESS.md — 进度/已知问题/下一步
