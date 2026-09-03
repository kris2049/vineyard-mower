# Vineyard 项目进度

> 最后更新: 2026-08-24 | 工作空间: D:\vineyard

## 项目目标

葡萄园割草机器人: 视觉 + IMU + RTK + LiDAR SLAM 自主割草。电脑做主控, ESP32-S3 做下位机执行层。

## 硬件状态

| 部件 | 型号 | 状态 |
|---|---|---|
| 主控 | 微雪 ESP32-S3 (双核240MHz, 16MB PSRAM) | ✅ 运行中 |
| IMU | MPU-6050 (GY-521), I2C 0x68, SDA=17 SCL=18 | ✅ 已驱动 |
| 电机驱动 | TB6612FNG 四通道, 20kHz PWM | ✅ |
| 电机 | 4×直流减速电机 | ✅ |
| 电源 | 12V 锂电池 | ✅ |
| WiFi | CMCC-1813 @ 192.168.1.7 (RSSI ~-50) | ✅ |

## 固件功能 (vineyard_fw, ESP-IDF v6.0.2)

### HTTP 接口 (http://192.168.1.7)

| 接口 | 功能 |
|---|---|
| `/` | Web 遥控页面 (方向 + 调速 + WiFi Manager) |
| `/cmd?act=up/down/left/right/stop&spd=N` | 电机控制 |
| `/stop` | 紧急停止 |
| `/status` | WiFi/IMU 状态 JSON (含 imu 检测结果) |
| `/imu` | IMU 实时监控页面 (20Hz, 人工地平线水平仪 + 曲线) |
| `/imu/data` | 六轴数据 JSON (车体坐标系: x前 y左 z上) |
| `/scan` | WiFi 扫描 (配网) |
| `/connect` | WiFi 配置 (POST, 存 NVS) |

### 其他能力

- **AP 配网**: APSTA 双模式, 热点 `Vineyard_BEEC` (开放, 192.168.4.1 配网页), STA 连不上时手机连热点配网, 无需重新烧录
- **IMU 坐标转换**: `mpu6050_to_body()`, 安装旋转 90° 修正 (车头=传感器+Y), 输出车体系与 ROS REP-103 一致
- **网络优化**: TCP_NODELAY + 关闭 modem sleep, HTTP 响应 81ms → 14ms, 轮询 18Hz

## 2026-08-24 工作记录

1. Profile 整理: 清理 Odoo 记忆, vineyard profile 专注葡萄园项目; 配置 visual 模型 (deepseek-v4-flash-vision-exp)
2. WiFi 配置更新: CMCC-1813 (原 CMCC-1409), 擦 NVS + 烧录
3. AP 配网模式: APSTA 双模式实现
4. IMU 检测: I2C 扫描固件自动发现 MPU-6050 (0x68, SDA=17 SCL=18)
5. MPU-6050 驱动: 初始化 + 六轴读取 + /imu 接口
6. IMU 监控页面: imu.html, 20Hz 轮询, 人工地平线
7. 安装方向验证: 三步测试法 (水平静止 / 逐轴倾斜 / 陀螺仪旋转), 确认 90° 旋转安装, 软件坐标修正
8. 性能优化: TCP_NODELAY + 关 modem sleep

## 已知问题

- [ ] vineyard_controller.py 走 TCP 8888, 与固件 HTTP 协议不匹配 (待修)
- [ ] motor.c `inverted` 标志与日志/注释矛盾 (FL=true vs 日志 FL/RL=false, 需上电实测统一)
- [ ] 原生 USB (COM5) 打开串口会触发复位导致枚举失败, 恢复需芯片断电; 烧录/日志统一走 COM6 (CH343)
- [ ] sdkconfig flash 大小 2MB 与实际 32MB OPI flash 不符 (不影响运行)

## 下一步 (优先级)

1. 姿态解算: 互补滤波 (Python 仿真 → 移植 ESP32 → /attitude 接口)
2. 修 vineyard_controller.py (HTTP 协议, 键盘遥控恢复)
3. 修 motor.c inverted 矛盾 (上电实测)
4. ROS1 Noetic 环境 + cmd_vel 桥 (阶段 1 收尾)

## 参考

- 引脚分配: docs/pinout.md
- 烧录/编译环境坑: 见记忆 (COM6, IDF env 变量, ExecutionPolicy)
