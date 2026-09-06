# 项目交接说明 (Windows → Mac Codex)

> 本文件记录项目从 Windows 端 Hermes 转交到 Mac 端 Codex 的完整指引。
> 生成日期: 2026-08-24 | 来源: Windows Hermes profile "vineyard"

> **2026-09-06 更新**: 目录已重组 — `vineyard_fw/` → `firmware/`,
> `ota_flash.sh`/`capture_ota_boot.py`/`vineyard_controller.py` → `tools/`,
> 照片 → `hardware/`。下方历史内容保留原样, 以 CLAUDE.md 与 docs/PROGRESS.md 为准。

## 交接了什么

| 交付物 | 说明 |
|---|---|
| 源码 | `vineyard_fw/` 完整固件 (ESP-IDF v6.0.2, esp32s3) |
| 项目上下文 | `CLAUDE.md` — Codex 自动加载, 含硬件/协议/已知问题/环境搭建 |
| 文档 | `docs/pinout.md` (GPIO 全表), `docs/PROGRESS.md` (进度与待办) |
| 控制器 | `vineyard_controller.py` (⚠️ 已知问题: TCP 8888 与 HTTP 不匹配, 待修) |
| 硬件照片 | ESP32.jpg / MPU-6050.jpg / TB6612.jpg |

**已排除** (gitignore / zip 均不含, 需在 Mac 重建): `vineyard_fw/build/` (153MB 编译产物, 首次全量编译约 5-10 分钟), `.git/`, `__pycache__/`。

## 传输方式

- **git**: 本仓库初始 commit `0b20159`, 推送到私有远端后 Mac `git clone`
- **zip**: `vineyard_mower_handover.zip` (508KB, 根目录上一级), U 盘/网盘传输后解压

## Mac 端环境搭建

```bash
# 1. ESP-IDF v6.0.2 (与 Windows 同版本, sdkconfig 兼容)
mkdir -p ~/esp && cd ~/esp
git clone -b v6.0.2 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32s3
. ./export.sh

# 2. CH343 串口驱动 (若 /dev/cu.wchusbserial* 不出现)
#    macOS 新版多数内置; 否则装 WCH 官方驱动

# 3. 编译烧录
cd ~/vineyard-mower/firmware
idf.py build
ls /dev/cu.*          # 找串口, 一般是 /dev/cu.usbserial-XXX
idf.py -p /dev/cu.usbserial-XXX flash
idf.py -p /dev/cu.usbserial-XXX monitor   # 看日志 (115200)
```

## 关键状态速查 (Windows 端 2026-08-24 实测)

- WiFi: STA `CMCC-1813` / `gy05961813`(存 NVS, 不随代码走); 当前 IP 192.168.1.7
- AP 热点: `Vineyard_BEEC` (开放), 配网页 http://192.168.4.1
- IMU: MPU-6050 @ 0x68, SDA=GPIO17 SCL=GPIO18, 已做车体坐标转换 (`mpu6050_to_body`), **勿重复转换**
- HTTP: `/cmd` 电机, `/imu/data` 六轴(车体系), `/status` WiFi+IMU, `/scan`+`/connect` 配网
- 数据格式: 加速度 ±2g (16384 LSB/g), 陀螺仪 ±250dps (131 LSB/dps)

## Windows 端注意事项 (若还在 Windows 上开发)

- 烧录/读日志走 **COM6** (CH343); **勿用 COM5** (原生 USB, 打开串口会触发复位导致枚举失败, 恢复需断电重启)
- PowerShell 编译需: `-ExecutionPolicy Bypass` + `IDF_PYTHON_CHECK_CONSTRAINTS=0` + `ESP_IDF_VERSION=6.0.2`
- 详见本机 Hermes 记忆与技能 `esp32-idf-workflow`

## 已知问题 (转交时未修)

1. `vineyard_controller.py` TCP 8888 与固件 HTTP 不匹配
2. `motor.c` inverted 数组 (FL=true,FR=true) 与日志/注释矛盾
3. sdkconfig flash 2MB vs 实际 32MB (无害警告)

## 下一步 (见 docs/PROGRESS.md)

姿态解算互补滤波 (Python 仿真 → 移植 → /attitude 接口) → 修 controller.py → 修 motor inverted → ROS1 Noetic + cmd_vel 桥
