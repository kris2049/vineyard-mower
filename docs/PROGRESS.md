# Vineyard 项目进度

> 最后更新: 2026-08-24 | 工作空间: D:\vineyard

> **2026-09-06 目录重组**: `vineyard_fw/` → `firmware/`, PC 工具 → `tools/`,
> 硬件照片 → `hardware/`。下方历史条目中的旧路径/旧命令为当时实况, 保留不改;
> 当前以 CLAUDE.md / README.md 的目录说明为准。

## 2026-11-02 新底盘开发启动

- 停止在旧车上的原型迭代; 新方案使用四只新行走电机 + ESP32 + IMU + 欧标铝合金型材。
- 完成底盘 v0.1 概念设计:
  - `hardware/chassis/DESIGN.md`: 4WD 滑移转向, 4040 主框架 + 2020 电控平台,
    轮径 125/轴距 500/轮距 440/主框 380×700, 切割清单、BOM、装配顺序、电控/IMU 布置。
  - `hardware/chassis/chassis_layout.svg`: 俯视+侧视尺寸图。
  - `hardware/chassis/BOM.csv`: 采购清单。
  - `tools/chassis_calc.py`: 轮速/扭矩需求与切割清单参数化核算。
- 电机参数确认 (2026-11-02): 4× 24V 100W, 1:50, 额定80rpm/12.88N·m,
  峰值38.64N·m, 额定6.4A/峰值19A, IP40/1.47kg; 轴Ø12×20, 键4×15,
  减速器63mm+电机体75mm, 外径57mm, 4×M5 BCD46。
- 核算: Ø125轮额定车速0.52m/s(空载0.65), 30kg级整车每轮需求约8.4kgf·cm,
  额定12.88N·m(131kgf·cm)余量15.6x -> 动力受轮胎附着限制, 必须电流限制/软启动;
  四电机额定25.6A/峰值76A, 需 BTS7960×4、24V 30Ah 100A BMS、80A主保险。
- 悬挂方案: 前轴两轮一根整体摇摆梁(绕纵向轴左右摇±5°)，横梁中心接中央摇臂+
  线圈弹簧(竖向±20mm)；后轴第一版固定(三点支撑)。PPS刚性线束桥成立，
  线束经横梁内槽→空心枢轴→车架接线盒。新增 `suspension_layout.svg/png`。
  车架抬高: 4040下沿135mm(为Ø67 PPS筒+20mm上跳留19mm余量), 平台245mm。
- **待输入**: 电机是否带编码器/抱闸、轮毂型号(12mm孔+4mm键槽)、电池尺寸重量、
  PPS制造方式(PPS-CF打印/CNC)、20mm轴端是否带螺纹、后轴是否也做摇摆梁。

## 2026-11-03 Fusion 360 API 建模

- 安装并启动本地 Fusion Add-in `CodexBridge` (127.0.0.1:8765, runOnStartup)，
  外部 Python 脚本可在 Fusion 主线程执行; 客户端 `tools/fusion_client.py`。
- 新增参数化建模脚本 `hardware/chassis/fusion_model.py`: 4040 车架 + 2020 平台、
  4× PPS 电机筒(半透明)/电机/减速器/轮组、前整体摇摆梁 + 中央摇臂/避震/扭矩拉杆、
  后固定轴、电池、电控盒、IMU、急停。
- 模型核对: 8 个组件 / 53 个实体; 世界坐标: 车架宽700×440(含轮),
  侧梁离地135, 平台245, 轮径125, 轮距440, 轴距500。
- 已导出 `hardware/chassis/exports/Vineyard_Chassis_v0.2.f3d` / `.step` / `.png`。
- 注意: Fusion API 的 `BRepBody` 无 transform 属性; 实体平移/旋转必须用
  `MoveFeatures.createInput2 + defineAsFreeMove`, 该坑已修复。
- **v0.3 结构细化** (同日): 4040/2020 改为真实 T 槽截面拉伸 (每根 38 个面;
  4040 单梁体积 784cm³ vs 实心1120cm³, 2020 168.6 vs 248);
  增加 4040/2020 角件、横梁连接件、M5/M6 螺栓头 (10_Connectors, 44+ 实体);
  增加 3mm 电控托盘 + 4 个支柱、3mm 电池托盘 + 吊架/2020横撑;
  电池/电控不再悬空。模型共 10 组件 / 117 实体,
  导出 `hardware/chassis/exports/Vineyard_Chassis_v0.3.*`。
- **v0.4 葡萄园工况修正** (同日):
  - 新增前置刀盘系统预留: 340×260×90mm 包络 (X=340–600, Z=35–125),
    Ø300 刀片盘、刀盘电机、4 点快拆挂架、防蹭滚轮、前保险杠、二次限位要求;
    前伸 4040 框架 +1200mm (总 4100mm, 采购4200), 整车长 1030mm。
  - 电池改为全包围: 3mm 箱体+上盖、两条钢带、独立Ø3钢索二次防脱;
    电池后移至中心X=-140, Z=60–128, 避开前置刀盘并配平重心。
  - 前悬臂/避震/扭矩拉杆两端补齐双剪切耳板+Ø10/Ø12销轴, 不再悬空;
    后固定轴加M8固定螺栓。
  - 估算整车31kg, CG约X=+50mm/Z=106mm, 前轴静载约60%; 电池托架保留±30mm调节。
  - Fusion 模型 12 组件 / 174 实体, 电池二次防脱钢索已建模, 导出 `Vineyard_Chassis_v0.4.*`。
  - 新增 `deck_battery_layout.svg/png` 说明前置刀盘包络、电池三道约束和CG位置。
- **v0.5 中置刀条刀盘 + 前轴铰接细节** (同日):
  - 刀盘移到机器正下方: 包络 320×340×90 (X=-160…160, Z=35…125);
    刀条300×40×10 + 两端甩刀60×30×6 + Ø80轮毂 + 刀盘电机预留板;
    3mm钢壳/前后挡帘/四角防蹭轮/四点快挂/前后保险杠。
  - 车架加长到800mm、轴距600mm, 前后保险杠总长约840mm;
    电池后置 X=-360…-180, Z=105…194 (避开后电机PPS筒), 与刀盘后护板留20mm。
  - 前悬臂/避震/扭矩拉杆补齐双剪切耳板、Ø10/Ø12销轴、衬套/锁紧结构;
    新增 `front_axle_detail.svg/png` 爆炸细节图。
  - CG估算约X=-70/Z=119, 前轴约38%/后轴62%; 电池支架可调, 实称后复算。
  - Fusion 模型 12组件/188实体, 导出 `Vineyard_Chassis_v0.5.*`;
    `deck_battery_layout` 重画为中置刀盘布局。
- **v0.6 圆形刀盘 + 欧标连接件全覆盖 + 双RTK** (同日):
  - 刀盘改为圆形 Ø340×90 钢壳 + 上下盖板 + 侧排草口, 内部刀条300 + 两端甩刀;
    140×140 电机安装板保留。
  - 所有 4040/2020 交接处建模 L 角件 + M5/M6 螺栓 (端梁4组/轴位4组/电池梁2组/
    平台角4组/立柱8组/电池横撑4组/刀盘横梁4组)。
  - 前悬臂 6 处销轴补齐: 双剪切耳板 + 青铜衬套 + R形销; 扭矩拉杆加杆端关节轴承。
  - 新增双 RTK 航向天线: X=±350 (基线700mm), Ø12桅杆+Ø120地网+Ø60天线,
    相位中心约420mm; 天线横梁 2×300mm 2020。
  - 模型 13组件/263实体, 外形 840×486×441.5 mm, 导出 `Vineyard_Chassis_v0.6.*`。
- **v0.7 前悬臂标准件/攻丝连接/低矮RTK** (同日):
  - 前悬臂不再悬空: 新增 4040 支点横梁(X=+180); 中央摇臂改为 4040 型材 +
    两端 M12 杆端; 中央纵向枢轴改为 Ø20 不锈钢轴 + 2×UCP204 带座球轴承。
  - 连接方案: 端梁/轴位梁/电池梁端面攻丝 M8 穿侧梁螺栓; 2020 横梁/立柱攻丝 M6;
    仅槽面搭接处(电池横撑、刀盘承重梁)保留角件。
  - RTK 天线低矮化: 直接装在 2020 天线横梁上, Ø140×18 扼流圈地网 + 天线,
    顶端约 299 mm, 不再使用高桅杆, 降低挂树枝风险。
  - 防蹭滚轮改为转轴沿左右方向(Y), 实现前后滚动。
  - 模型 13组件/214实体, 外形 840×486×325 mm, 导出 `Vineyard_Chassis_v0.7.*`。
- **v0.8 电池欧标托底 + 悬臂挂点修正 + 刀盘暂缓** (同日):
  - 电池改为底部欧标型材托底: 2×340mm 底梁 + 2×160mm 底梁横组成框架,
    端支座连侧梁; 顶部仅保留压板+M6压杆压紧; 独立钢索二次防脱。
  - 前悬臂检查: 避震上支点挂到 X=+180 支点横梁, 下支点夹 4040 摇臂;
    扭矩拉杆改为左右对称两根; UCP204 轴承移到前横梁上; 无悬空杆件。
  - 刀盘护罩/刀片按用户要求移除, 两轴间保留 Ø340 预留空间。
  - CG 重算(无刀盘): X=-84/Z=126, 前轴约36%。
  - 模型 12组件/196实体, 导出 `Vineyard_Chassis_v0.8.*`。
- **v0.9 清理** (同日):
  - RTK 天线组件与天线横梁/立柱全部移除 (方案保留在 DESIGN 8.3)。
  - 删除重心标记方块 (CG 数字写在文档, 模型不放悬浮体)。
  - 电池斜向二次防脱钢索从模型移除 (实物加装, 避免悬浮细杆);
    底部欧标托底框架 + 压板/压杆保留。
  - 模型 10组件/177实体, 840×486×325 mm, 导出 `Vineyard_Chassis_v0.9.*`。
- **v0.10 电池四边框 + 悬浮件清理** (同日):
  - 电池改为 2020 欧标四边框(340×2 + 180×2) + 3mm底板, 电池坐进框内;
    四角 M6 穿螺栓, 纵梁端支座连侧梁; 压板/压杆取消。
  - 修悬浮件: 电控托盘加宽到 620×290 落在 2020 平台上; IMU 落到托盘上;
    熔断器贴到电池箱壁; UCP204 改为贴梁轴承座箱体(螺栓入梁); PPS 筒加两道抱箍。
  - 模型 10组件/178实体, 导出 `Vineyard_Chassis_v0.10.*`。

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
| `/ota` (GET) | OTA 固件上传页 |
| `/ota` (POST) | 网络烧录: 上传固件 bin, 校验后写入 OTA 分区并重启 |

### 网络烧录 (OTA, 2026-09-03 实现, 待硬件实测)

- 分区表改为 `factory + ota_0 + ota_1` (各 2MB, 见 `partitions.csv`), flash 修正为 32MB
- 上传接口: `POST /ota` (原始二进制 body) + 上传页 `GET /ota`; 根目录 `ota_flash.sh` 一键推送
- 开启 bootloader 回滚: 新固件正常启动后 `ota_mark_app_valid()` 确认, 启动失败自动回退旧版
- ⚠️ 首次必须 USB 烧录一次新分区表/bootloader (会烧掉旧的单 factory 布局), 之后全走网络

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

## 2026-09-03 工作记录 (Mac Codex 接手)

1. OTA 网络烧录实现: `ota.c/h` + `/ota` 上传页 + `ota_flash.sh`, 分区表升级为 factory/ota_0/ota_1, flash 改 32MB, 开启启动回滚保护
2. Mac 环境: ESP-IDF v6.0.2 安装完成 (gitee 镜像 + 子模块 tarball 补齐), cmake/ninja 就绪
3. 编译通过: vineyard_fw.bin ≈ 885KB, 分区表 nvs/otadata/phy_init/factory/ota_0/ota_1 生成正确
4. 状态: **已编译, 未上电实测** — 下一步插板 USB 引导一次即可测 OTA

## 2026-09-04 工作记录 (Mac Codex)

1. USB 引导烧录成功: 新分区表 (factory+ota_0/ota_1) + OTA 引导数据 + 固件, 从 factory 正常启动
2. WiFi 配网修复 (手机连热点场景):
   - 症状: 配网页 `/scan` 返回空 / 热点搜不到 / 手机无法连接
   - 根因: STA 无缝重连 (失败即重试) 的信道扫描抢占无线, 打断 AP beacon
   - 修复: 扫描时暂停 STA 重连; 掉线改为 3s 低频重连 (wifi_reconnect_task); 有 AP 客户端时暂停 STA 重连; 增加 AP 客户端日志
3. 配网完成: WiFi 从 CMCC-1813 改为 **CMCC-yesp** (存 NVS), STA IP 192.168.1.6
4. **网络 OTA 实测通过**: `./ota_flash.sh 192.168.1.6` 连续两次成功, ota_0 @0x220000 → ota_1 @0x420000 交替, 每次重启后 `OTA app (ota_x) marked valid: ESP_OK`, WiFi/HTTP 自动恢复, NVS WiFi 配置未丢失
5. 当前固件运行在 ota_1 分区; IMU 本次启动扫描命中 0x68 (SDA=17 SCL=18), `/status` imu 字段正常
6. Bug 修复 (待烧录验证): 配网后点右上角网络按钮会断网 — 根因是前端 `openWifi()` 自动调 `doScan()`, 而固件 `/scan` 无条件断开已连接 STA; 已改为: 打开弹窗仅显示详情(不自动扫描), `/scan` 已连接时直接扫描不断开, 仅在连接/重试占用时才断开并立即恢复
7. Bug 修复 (2026-09-04 已验证): 配网密码错误无提示 — 根因: /connect 存完配置立即回 OK, 失败原因只存在于事件回调里, 页面收不到。已实现: 异步 wifi_connect_task 尝试连接, **成功才写 NVS**, 失败恢复旧配置并记录原因 (`/status` 新增 state/err, 错误码 15/202/204/2 → "认证失败, 请检查 WiFi 密码"); 前端 Connect 后轮询 /status 显示结果, 弹窗不自动关闭; /connect 立即回 OK 前留 300ms 响应窗口
8. **IMU 安装方向实测确认正确** (2026-09-04): 抬车头到垂直 → pitch 一路升到 +90° (ax→+1g); 抬左轮到垂直 → roll 升到 +90° (ay→+1g)。确认芯片自身 +Y=车头 / +X=车右 / +Z=上, 修正后输出 x前 y左 z上, 与前端一致。另: 芯片左侧杜邦线公头略微垫起, 导致静置 roll≈4°、az≈1.05g, 属零偏/非绝对水平, 非安装轴错。已把 mpu6050.c 里"车头=+Y, 左=-X"的歧义注释改写清楚

## 2026-09-05 工作记录 (Mac Codex)

1. **编码器 OPI flash 冲突已修复** (网络 OTA 两次成功, 无回滚):
   - 根因: 板子为 OPI(Octal) flash, 占用 GPIO 26~37; 原 `encoder.h` 把右前 FR 编码器配到 GPIO 35/36, 命中 flash 引脚 → flash 失联 → 启动 ~1.2s `TG1WDT_SYS_RST` → bootloader 回滚到旧 app。
   - 修复: FR A/B 改为空闲 GPIO 41/42 (见 encoder.h 宏注释 + docs/pinout.md)。
   - 验证: 日志 `右前FR: A=41 B=42 unit ok` / `encoder ready: 4 channels, PPR=260` / `OTA app (ota_1) marked valid: ESP_OK`; `/status` 返回 `fw":"mower-enc260"`, `/encoder/data` 返回 `ppr:260`, `counts=[0,0,0,0]` (车静止)。
   - ⚠️ **待用户物理改线**: FR 编码器两根线当前仍插在 35/36, 需挪到 41/42, 否则该路不读脉冲。
2. 硬件状态更新: WiFi CMCC-yesp @ 192.168.1.4 (RSSI ~-43), 串口 /dev/cu.usbmodem5B910418201, 固件运行在 ota_1 分区。

## 2026-09-05 标定记录 (Mac Codex, 会话续)

1. **FR 改线已实测通过**: 用户把右前编码器两线从 35/36 挪到 GPIO 41/42 后, 手转右前轮,
   `/encoder/data` 中 `counts[2]` (FR) 从 0 变为 -16, 确认 OPI flash 冲突修复且 41/42 能读到脉冲。
2. **电机通道↔轮子映射已确认** (用户提供): 驱动板 A=左后, B=左前, C=右前, D=右后,
   与 `motor.h` 的 `motor_id_t` (FL=0,RL=1,FR=2,RR=3) / 通道定义完全一致。
3. **顺带发现 motor.c inverted 矛盾** (待驱动测试): `motor_pins` 数组 `inverted` = FL=true, RL=false, FR=true, RR=false,
   但注释/日志意图为"左轮不反、右轮反" (FL=false, RL=false, FR=true, RR=true)。FL 与 RR 标志和意图不符,
   需上电驱动实测各电机实际转向后才能改对, 不可盲目翻转。
4. **计数偏小的原因**: FR 单圈手转只读到 -16, 因右前轮经 1:20 减速, 手动只转动了一小段角度所致;
   一圈应产生几百到上千脉码。更可靠标定方式: 抬轮悬空后转精确整数圈, 或直接驱动电机测。
5. **新增发现: RL 编码器 A 相用了 GPIO 37 (同为 OPI flash 引脚) 读不到**。已把 `ENC_RL_A` 从 37 改到 GPIO 3
   (B 相 38 保留), 重建 OTA 成功, 日志 `左后RL: A=3 B=38 unit ok`, 运行在 ota_0。
6. **四路驱动实测 (四轮悬空, `/cmd?act=up&spd=400` 约 1s)**: FL=+8566, FR=+8816, RR=-9293, RL=0 (改线前)。
   - RL=0 证实 GPIO 37 读不到, 已改 3, 等待用户物理挪线后复测。
   - 方向符号: FL/FR 为正、RR 为负, 与 `inverted` 数组 (FL=true,RL=false,FR=true,RR=false) 相关,
     待四路都能读后再统一标定 `inverted` (意图: 左轮不反、右轮反)。
7. **四向运动实测全部确认正确** (2026-09-05, 地面, `/cmd?act=up/down/right/left&spd=420` 各约 1.5s):
   前进(up)、后退(down)、原地右转(right)、原地左转(left) 方向均与预期一致, 无侧偏。
   - 编码器计数 (FL,RL,FR,RR, PPR=260): up=[+,−,+,−], down=[−,+,−,+],
     right=[+,+,+,+], left=[−,−,−,−] (符号仅反映各路 A/B 相序, 与物理转向非一一对应)。
   - 结论: `inverted` 数组 FL=true/RL=false/FR=true/RR=false **实测正确**, 评论区与日志已按此改写,
     数组值保持不变, 后续勿按"左右侧镜像"等推断改动。
8. **WiFi 状态机重构 + 密码错误提示 + 配网后自动跳转** (2026-09-05, 网络 OTA 已验证):
   - 新增显式 STA 状态机 `sta_state_t` (STA_OFFLINE / STA_CONNECTING / STA_ONLINE), 取代原先
     "分散 bool + 事件位 + sleep 竞态"。事件处理器是状态驱动, 重连/扫描/配网据此决策。
   - 密码错误可靠提示: DISCONNECTED 在手动配网期间按 reason 翻译成"认证失败, 请检查 WiFi 密码"
     等写入 `s_conn_err`, /status 报 state=failed + err, 前端显示明显。
   - 配网成功后前端自动 `location.href='http://<新IP>/'` (解决原先配网后页面还停在旧热点 IP 的断链)。
   - 扫描: 已在线(ONLINE)直接扫不断线; 在线却扫不动返回 scan_busy 也不断线 (不再为扫描断开 STA)。
   - 已 OTA 刷写, 重启后自动重连回 CMCC-yesp (192.168.1.4), /encoder/data 正常。
9. **编码器极性归一化: 前进=+ 统一约定** (2026-09-05, 架空实测验证):
   - encoder.c 新增每路极性表 enc_polarity = [+1,-1,+1,-1] (源自 up 实测 raw 符号 FL=+ RL=- FR=+ RR=-),
     采样时乘极性再累加, counts/pps/rps 统一为 "小车前进(up)=正"。
   - 架空实测 (spd=400, ~1.5s): up -> counts=[+7229,+7184,+7080,+7178] 全正;
     down -> counts=[-7345,-7153,-7440,-7302] 全负; 四轮 rps 约 18~19 一致, 极性未写反。
   - 意义: 符号现在真实反映车轮方向, 后续里程/闭环可直接使用。
10. **PPR 实测标定 = 1040 (写入 NVS, 持久化)** (2026-09-05):
    - 架空慢速 (spd=50, 约0.29转/秒) 数 5 圈, 盯右后轮 (标记停在1~2点间):
      RR counts=5384 -> PPR = 5384/(5+~0.125) ≈ 1042~1059, 判定真实值 = 1040
      (= 13线 × 4倍频(正交双通道边沿) × 减速比20)。旧值 260 只是单边计数, 偏小 4 倍。
    - encoder.c: PPR 支持 NVS 持久化 (key enc_ppr), 新增 GET /encoder/ppr?value=N 运行时标定;
      前端 encoder.html 加输入框"保存 PPR"。
    - 重启验证: /encoder/ppr 返回 1040, 掉电不丢。
11. **IMU 静态校准 (陀螺零偏 + 安装倾角 + 模长归一化, 写 NVS)** (2026-09-05):
    - 显式触发 (不自动判断静止): 页面按钮 / POST /imu/calib run; 采样 ~1.2s 后自动校验
      静止性 (陀螺标准差) 与水平性 (|A|≈1g), 失败给中文原因。
    - 保存: 车体系陀螺零偏 gb + 安装倾角旋转矩阵 R (Rodrigues, A0->+Z) + scale=16384/|A0|。
      之后 /imu/data 自动补偿 (mpu6050_read_body)。
    - 实测: 修正 roll -2.5° / pitch -0.3°; 静止输出 ax≈0, ay≈0, az≈16384(1.000g±0.5%),
      陀螺≈±0.25dps 噪声。重启后 "已校准 (上次开机加载)" 生效, az≈1.008g (单点近似, 可接受)。
    - 说明: 单点校准无法区分零偏/增益/倾角, 属实用近似; 完整 6 点加速度标定留到姿态解算阶段。
    - 期间发现: IMU 架空/震动后杜邦线松动导致 imu:none, 重新插紧后恢复 (非固件问题)。
12. **Mahony 姿态互补滤波 (先于 Madgwick 选定并落地)** (2026-09-05):
    - 新增 main/mahony.c|h (纯数学, MIT 思路自实现, 无框架依赖): 四元数互补滤波,
      kp/ki 可调, 输入车体系校准后数据 (gyro rad/s, accel g)。
    - 新增 main/attitude.c|h: 100Hz 后台任务喂 Mahony, 维护 roll/pitch/yaw;
      /attitude 返回度值, 支持 ?kp=&ki= 运行时调参; imu.html 显示滤波后姿态。
    - 踩坑: 初版采样 5ms -> ESP-IDF 默认 tick 10ms, pdMS_TO_TICKS(5)=0,
      xTaskDelayUntil 断言崩溃, OTA 自动回滚。改为 10ms(100Hz)+0 保护后正常。
    - 实测 (静止水平): roll -0.05°~-0.02°, pitch 0.01°~0.03° 稳定;
      yaw 约 0.5°/s 漂移 (无磁力计 + ki=0, 属预期, 不影响 roll/pitch)。
    - 实测符号验证通过 (用户): 抬车头 -> pitch 正, 抬左侧 -> roll 正, 与车体一致。
    - 待办: 动态/割草振动场景调 kp; yaw 无磁力计会漂 (后续可用轮速里程计/磁力计补)。
13. **遥控脚本重写 (macOS/Linux, HTTP)** (2026-09-05):
    - vineyard_controller.py 由 Windows msvcrt + TCP8888 改为 curses + HTTP (/cmd),
      无第三方依赖; WASD/方向键移动, 空格停, 1/2/3档 + -/=调速, 松键 0.4s 自动停;
      界面实时显示 四轮 rps + Mahony 姿态。已用小车接口实测。
14. **轮速闭环 PID (100Hz, PI+前馈)** (2026-09-05):
    - main/drive.c: 目标 rps(归一化: 前进=+), out = ff*target + kp*err + ki*∫err;
      接口 /vel(设速) /pid(调参查询) /reboot(远程重启); /cmd 开环与闭环互斥。
    - 架空标定并固化为默认: kp=20 ki=20 ff=95。实测 1/2/3/4/-2 rps 稳态误差 ±5% 内,
      四轮一致, 无振荡; /encoder/data 冻结问题已定位并修复。
    - **重要 bug 修复 (编码器锁死)**: 毛刺跳变后旧代码"跳过但不重设基线", 导致
      raw 已变而 last 停留旧值, 之后每拍 delta 都超阈值被永久跳过 -> counts/pps 冻结
      (现象: 采样心跳正常、rd_err=0、rps 恒为旧值)。修复: 毛刺拍直接把 last 重同步到
      当前值再丢弃该拍; drive 增加编码器心跳看门狗(150ms 停滞即急停)。
    - 健康诊断: /encoder/data 增加 samples/rd_err/raw 字段; /pid 增加 ticks。
    - 待办: 落地负载(地面)场景复核增益; 后续加"前进距离/转角"指令与里程计。

## 已知问题

- [x] ~~sdkconfig flash 2MB 与实际 32MB 不符~~ (2026-09-03 改 32MB + OTA 分区表)
- [x] ~~删除编码器 ENC_UNITS_TO_SETUP 调试开关 + 每路状态透出 (keep-going 掩盖错误)~~ (2026-09-05)
     实现: encoder_channel_ok() / /encoder/data 加 "ch":[..], 前端把坏的那路标红"未就绪";
     删掉 `#ifndef ENC_UNITS_TO_SETUP` 诊断残留, encoder_init 固定遍历 MOTOR_COUNT。
     已网络 OTA 验证: /encoder/data -> "ch":[1,1,1,1], 四路就绪。
- [x] ~~FR/RL 编码器引脚 (原 35/36/37) 已挪到 41/42/3, 四路实测就绪~~
- [x] ~~PPR 未标定~~ (2026-09-05 实测 = 1040, 已写 NVS 持久化)
- [x] ~~IMU 倾斜/零偏仅注释带过~~ (2026-09-05 实现 /imu/calib 静态校准, 写 NVS)
- [ ] vineyard_controller.py 走 TCP 8888 + msvcrt (Windows-only), 与固件 HTTP 不匹配 (待重写)
- [x] ~~motor.c `inverted` 标志与日志/注释矛盾~~ (2026-09-05 实测: 数组 FL=true/RL=false/FR=true/RR=false 正确, 已改注释与日志)
- [ ] 原生 USB (COM5) 打开串口会触发复位导致枚举失败, 恢复需芯片断电; 烧录/日志统一走 COM6 (CH343)
- [x] ~~OTA 未上电实测~~ (2026-09-04 通过: 首次 USB 引导 + 两次网络刷写交替 + mark valid 验证)
- [ ] (可选) 回滚实测: 故意刷一个启动即崩溃的固件, 验证 bootloader 自动回退
- [ ] i2c_scan 偶发 probe 超时 (首个候选引脚首次探测失败, 重试/下次启动正常; 现象无害, 但 /status 偶发 imu=none)

## 下一步 (优先级)

1. (可选) 回滚实测: 故意刷坏固件验证自动回退
2. 修 vineyard_controller.py (改 HTTP + macOS 键盘, 无线遥控恢复)
3. 姿态解算: 互补滤波 (Python 仿真 → 移植 ESP32 → /attitude 接口)
4. (已完成) 修 motor.c inverted 矛盾 —— 已实测并改写注释/日志
5. (基本完成) Mahony /attitude: 符号已实测; 剩振动场景 kp 调参 (后续接姿态闭环/ROS)
6. (基本完成) 遥控脚本 + 轮速闭环 PID (架空标定 ±5%, 待地面复核)
5. ROS1 Noetic 环境 + cmd_vel 桥 (阶段 1 收尾)

## 参考

- 引脚分配: docs/pinout.md
- 烧录/编译环境坑: 见记忆 (COM6, IDF env 变量, ExecutionPolicy)
