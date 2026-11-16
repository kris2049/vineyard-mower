# 项目交接文档（2026-11-09）— 葡萄园割草机器人底盘

> 本文件供接手的 agent 快速进入状态。仓库根目录 = 项目根目录。

## 一、当前工作焦点

1. **底盘参数化建模**：用 Fusion 360 Python API 生成整机底盘模型（`hardware/chassis/fusion_model.py`）。
2. **单电机精细化模型**：`hardware/chassis/fusion_motor_model.py`（已按用户实测参数反复核对，接近定稿）。

旧车固件（ESP32 遥控/PID/IMU）已完成可运行，当前不再推进。

## 二、硬性规则（来自用户，必须遵守）

1. **GitHub 远端操作一律等用户明确指令**（说“推送”才 push）。本地 commit 可以随时做。
2. 模型里**不允许悬空结构、不允许穿模、不允许不符合物理定律**；每次改完用
   包围盒两两核查（见第六节），只允许“设计内的接触”（横梁穿筒、螺栓过孔、轴穿轴承等）。
3. 结构连接原则：型材端面能攻丝就攻丝（M8/M6 穿螺栓），不能攻丝才用支座/角件。
4. 电机**只能靠前端面固定**（4×M5、BCD46，与输出轴同面），禁止侧面夹持；
   车轮径向力必须走 传动轴→7201B 轴承对→法兰板→横梁→车架，不经过电机轴。
5. Fusion 窗口卫生：每次生成只保留最新窗口（脚本已自动关旧窗口）；
   Fusion 数据面板同名文件只保留最新一份（多余用 `DataFile.deleteMe()` 删）。

## 三、工具链与运行方式

- 本地 Fusion Add-in `CodexBridge` 监听 `127.0.0.1:8765`，源码在
  `tools/fusion_addin/CodexBridge/`，已安装到
  `~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns/CodexBridge/`
  （Fusion 需在运行；若未运行用 `open "/Applications/Autodesk Fusion.app"` 启动，
  端口起来前脚本会 Connection refused，轮询等桥起来即可）。
- 客户端 `tools/fusion_client.py`：
  ```bash
  python3 tools/fusion_client.py --ping
  python3 tools/fusion_client.py --file hardware/chassis/fusion_model.py
  python3 tools/fusion_client.py --code '...'   # 任意 API 代码
  ```
- 脚本内坐标系：X=前，Y=左，Z=上，单位 mm；Fusion API 内部单位 cm（`MM=0.1`）。

## 四、已踩过的坑（务必沿用现有做法）

1. `BRepBody` 没有 transform：实体平移/旋转必须走
   `MoveFeatures.createInput2 + defineAsFreeMove`（脚本内 `move_body()`）。
2. 同心圆草图会得到 2 个 profile，取面积最大者（`tube()`）。
3. 关掉旧文档后桥接环境注入的全局 `design` 会变已删除对象：
   设计对象要从 `doc.products.itemByProductType("DesignProductType")` 显式获取，
   参数写入用 `add_params(design)` 显式传参。
4. STEP 导出第一次常只有 544 字节（失败），**必须重新执行一次** `em.execute(...)`，
   以第二次文件大小（>1MB）为准。
5. 截图：`saveAsImageFile` 前必须 `cam.isFitView = True` 且 `time.sleep(0.8)`，
   否则不同视角会得到同一张空白图；有图像能力的 agent 直接看图检查，
   无图像能力时用包围盒两两核查代替目检。
6. 材质：`app.materialLibraries` 里按中文名取，如 `铝 6061`、`钢，油漆面层，深灰`、
   `不锈钢，拉丝`、`橡胶，黑色`、`铜，合金`、`钢，镀锌`、`铝，蓝色阳极电镀`。
   `body.material = mat` 赋值（`paint()` 帮助函数）。
7. **管件 profile 选择**：同心圆草图会生成 2 个 profile（内实心圆盘 + 环形），
   不要用 `max(area)` 选——内盘面积可能更大，管子会变成实心棒。正确做法：
   选 `profileLoops.count == 2` 的那个环形（`tube()` 已修）。
7. 保存 f3d：`doc.saveAs(name, app.data.activeFolder, "", "")`；本地文件实际存于
   `~/Library/Application Support/Autodesk/Autodesk Fusion 360/FPA2XBCLKE3GMNBJ/W.login/F/`
   （文件名带 UUID 前缀，取最新 mtime 的拷回 `hardware/chassis/exports/`）。
8. 导出产物命名：`Vineyard_Chassis_vX.YY.{f3d,step,png}`；视图图可加 `_side/_front` 后缀。

## 五、底盘当前状态（v0.15，`hardware/chassis/fusion_model.py`）

关键几何（mm）：

| 项目 | 值 |
|---|---|
| 车架 | 4040 侧梁 Z=182..222，外形约 900×548 |
| 轮 | 255×78 充气胎 ×4，轮距 470，轴距 600，轴心 Z=127.5 |
| 传动链 | 电机轴(Ø12×22) → 梅花联轴器(Ø40×60,实物) → 传动轴(Ø12) → M12锁母 → 7201B DB P5(开式,轻预紧) 轴承对 → 轮毂(待定) → 轮 |
| 轴承座 | 外Ø44/内Ø32 长68，焊 Ø72×8 法兰板；法兰板用 2×M10 锁横梁端面（横梁 ±174） |
| 电机固定 | 4×M5 从轮侧穿法兰板拧入电机端面（BCD46），机体悬伸内侧 |
| 横梁 | 前摇摆梁/后固定梁 30×50 实心铝，中心 Z=83（68..98，从电机下方过） |
| 悬挂 | 前轴整体摇摆 + 枢轴耳板 + 4040 摇臂 + 中央线圈避震 + 2×M8 扭矩拉杆；后轴固定三点支撑 |
| 电池 | 2020 四边框固定于电控托盘后部（Z=265..345） |
| 驱动板 | 140×100×40 ×4 挂托盘下方 |
| 最低离地 | 68 mm（横梁下沿） |

组件：01_Frame_4040 / 02_Deck_2020 / 03_Wheels（`WHEELS_VISIBLE` 开关可关）/
04_Drive_Cartridge / 05_Motors_FaceMounted / 06_Front_Suspension /
07_Rear_Fixed_Axle / 08_Battery / 09_Electronics / 10_Mounts / 11_Connectors。

**注意**：底盘里的电机目前还是简化圆柱（Ø57 两段），需要按
`fusion_motor_model.py` 的定稿形状回填（用户已确认要继续做这一步）。

## 六、验证方法（无视觉时）

```bash
python3 tools/fusion_client.py --code '...遍历 bodies 的 boundingBox 输出 JSON...' > /tmp/bbox.json
```
然后本地两两判交：同组件内部跳过；11_Connectors（螺栓）与目标件的重叠视为
“螺栓过孔”允许；其余跨组件重叠逐条人工判定是否为设计内接触。

## 七、单电机模型定稿参数（`fusion_motor_model.py`）

- 输出轴 Ø12，固定面到轴顶 22mm，向固定面**外侧**伸出；平键 4×15 沿轴头顶端安装。
- 减速器 Ø57×63 一体件（含前端固定面）；电机本体 Ø57×75 一体件（含后盖）。
- 固定面 4×M5 孔，孔心圆 Ø46；无接线盒、无电缆、无散热鳍、无加强环。
- 材质：轴抛光不锈钢、键钢、机体/减速器深灰漆面钢、M5 孔位黑色标记。
- 电气：24V 100W，1:50，额定 80rpm / 12.88 N·m，峰值 38.64 N·m，IP40，1.47kg。

## 八、文档与导出物

- `hardware/chassis/DESIGN.md`：设计文档（参数表/结构/悬挂/传动轴/风险/待确认）。
- `hardware/chassis/BOM.csv`：采购清单。
- `docs/PROGRESS.md`：逐版本进度；`docs/HANDOVER.md`（旧交接，可忽略）。
- `hardware/chassis/exports/`：v0.2..v0.15 各版本 f3d/step/png；单电机
  `DriveMotor_24V100W.*`；`v015_corner_*.png` 传动角特写。
- `hardware/chassis/exports/` 新增: 轴承对 `Bearing7201B_DB_P5_Open.*`、
  单角模块 `DriveCorner_v0.2.*`（2026-11-17, 方案B+定稿三件套导入,
  轴向链详见 DESIGN.md 7.7；v0.1 已删除）。
- 旧车固件在 `firmware/`（ESP-IDF），与本阶段底盘工作无关。

## 九、下一步建议顺序

1. 单角模块 DriveCorner_v0.2 已按实物联轴器 Ø40×60 重排轴系并导入定稿三件套
  （DESIGN.md 7.7）；
   下一步把四角模块装配成整车（前轴摇摆梁 + 后轴固定梁），轮毂/轮胎法兰尺寸
   待用户给出后回填。
2. 电机形状回填：把 `fusion_motor_model.py` 的定稿形状替换角模块里的简化圆柱。
3. 复算横梁 2×M12 竖向间距 22mm 时的螺栓疲劳与横梁端面攻丝深度。
4. 刀盘系统（等刀盘电机定参数）与 CG 复算。

## 十、建模协作流程（用户约定，2026-11-10 起）

每条建模需求按固定四步走：

1. 用户描述建模需求；
2. agent 先检查描述是否符合基础物理限制与结构设计原则（尺寸自洽、无悬空/
   穿模、轴径-轴承-扭矩匹配、重心/干涉合理）。不符合 → 说明原因并给建议，
   等用户确认；符合 → 进入建模；
3. 建模前检查该模型是否已有建模脚本/文件：有 → 复用脚本、只保存并保留最新
   一份模型文件（Fusion 窗口、数据面板、exports 均只留最新）；无 → 新建脚本；
4. 建模完成后自检：包围盒两两判交 + 悬空/穿模扫描 + 力路径与连接合理性 +
   参数与用户规格逐项对照，并汇报结论。
