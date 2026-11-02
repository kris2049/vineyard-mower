# Vineyard Mower — 葡萄园割草机器人

ESP32-S3 四驱小车: 电机控制 + 编码器 + MPU-6050 IMU + WiFi HTTP 遥控/配网/OTA。
项目进度与硬件细节见 [docs/PROGRESS.md](docs/PROGRESS.md)、[docs/pinout.md](docs/pinout.md)。

## 目录结构

```
firmware/   ESP-IDF 固件工程 (原 vineyard_fw)
  main/       固件源码 + 内嵌网页 (index/imu/encoder/pid/ota)
  partitions.csv / sdkconfig.defaults
tools/      PC 侧工具
  ota_flash.sh          网络 OTA 烧录: tools/ota_flash.sh <IP>
  capture_ota_boot.py   串口抓 OTA 启动/崩溃日志
  vineyard_controller.py 键盘无线遥控 (curses + HTTP, macOS/Linux)
  fusion_client.py      Fusion CodexBridge 客户端
  fusion_addin/         Fusion 360 本地 TCP 桥 Add-in 源码
hardware/   硬件照片
  chassis/      新底盘设计: DESIGN.md / chassis_layout.svg / BOM.csv
docs/       文档: HANDOVER / PROGRESS / pinout
CLAUDE.md   给 AI 接手者的项目上下文 (路径/接口/约定)
```

## 新底盘开发 (2026-11 起)

旧车停止原型迭代，转入新底盘设计：欧标铝型材 4WD 滑移转向。

- 设计说明: [hardware/chassis/DESIGN.md](hardware/chassis/DESIGN.md)
- v0.5 布局图: [hardware/chassis/deck_battery_layout.svg](hardware/chassis/deck_battery_layout.svg)
- 早期核心车架参考: [hardware/chassis/chassis_layout.svg](hardware/chassis/chassis_layout.svg)
- 悬挂方案: [hardware/chassis/suspension_layout.svg](hardware/chassis/suspension_layout.svg)
- 前轴铰接细节: [hardware/chassis/front_axle_detail.svg](hardware/chassis/front_axle_detail.svg)
- 刀盘/电池/CG 布局: [hardware/chassis/deck_battery_layout.svg](hardware/chassis/deck_battery_layout.svg)
- 采购清单: [hardware/chassis/BOM.csv](hardware/chassis/BOM.csv)
- Fusion 参数化模型脚本: [hardware/chassis/fusion_model.py](hardware/chassis/fusion_model.py)
- Fusion 导出 v0.8:
  [F3D](hardware/chassis/exports/Vineyard_Chassis_v0.8.f3d) /
  [STEP](hardware/chassis/exports/Vineyard_Chassis_v0.8.step) /
  [预览](hardware/chassis/exports/Vineyard_Chassis_v0.8.png)
- 参数核算: `python3 tools/chassis_calc.py --motor-rpm 80 --torque-nm 12.88 --mass 30`

![底盘布局](hardware/chassis/chassis_layout.png)

![前轴被动悬挂](hardware/chassis/suspension_layout.png)

![前轴铰接细节](hardware/chassis/front_axle_detail.png)

![中置刀盘与电池安全布局](hardware/chassis/deck_battery_layout.png)

v0.8 基线：24V 100W / 1:50 / 80rpm / 12.88 N·m 四电机，轮径 125 mm（0.52 m/s）、
轴距 600 mm、轮距 440 mm、4040 车架 380×800 mm、2020 电控平台；
前轴整体摇摆梁 + 中央弹簧阻尼，后轴固定（三点支撑）。
刀盘系统暂缓：护罩与刀片不在模型中，两轴间保留 Ø340 空间；
电池由底部欧标型材框架托住（不从上面吊装）+ 箱体 + 压板/压杆 + 独立防脱钢索；
前后双 RTK 低矮安装（扼流圈地网，天线顶约 299 mm，基线 700 mm）；
横梁端面攻丝 M8/M6 穿螺栓，槽面搭接才用角件；
前悬臂支点 4040 横梁 + UCP204 轴承 + 4040 摇臂 + M12 杆端 + 双扭矩拉杆，
销轴带衬套/R 形销。
模型整体约 840×486×325 mm，估算重心约在轴距中心后 84 mm、离地 126 mm。

## 快速上手

```bash
# 编译
cd firmware
export IDF_SKIP_CHECK_SUBMODULES=1
. ~/esp/esp-idf/export.sh
idf.py build

# 网络 OTA (小车在线时, 无需 USB)
tools/ota_flash.sh 192.168.1.4

# 遥控 (macOS/Linux)
python3 tools/vineyard_controller.py 192.168.1.4
```

## 主要 HTTP 接口

| 接口 | 说明 |
|---|---|
| `/` | 遥控主页 (方向键 + PID 跳转 + WiFi Manager) |
| `/cmd?act=up/down/left/right/stop&spd=N` | 开环电机控制 |
| `/vel?fl=&rl=&fr=&rr=` | 轮速闭环目标 (rps) |
| `/pid` | PID 控制台页 (`?kp=&ki=&ff=` 或 `?json=1` 返回 JSON) |
| `/encoder` `/encoder/data` | 编码器页 / 数据 (PPR=1040, 前进为正) |
| `/imu` `/imu/calib` `/attitude` | IMU 监控 / 静态校准 / Mahony 姿态 |
| `/ota` | 网络固件升级 |
| `/reboot` | 远程重启 |

⚠️ 板子 12V 电池供电; 编译产物 `firmware/build/` 与机器相关 `firmware/sdkconfig` 不入库。
