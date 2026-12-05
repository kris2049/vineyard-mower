# GitHub/开源仓库侧调研：4 电机底盘方案（葡萄园割草场景）

日期：2026-11-17
调研范围：GitHub 与相关开源仓库中 4 电机（四轮独立驱动）底盘/割草机器人项目，
以及可作为参考的 2WD 基线与商用类比平台。

## 一、项目清单

| # | 仓库/项目 | 驱动拓扑 | 转向 | 悬挂 | 底盘/材料 | 许可证 | 关键数据 |
|---|---|---|---|---|---|---|---|
| G1 | [ClemensElflein/OpenMower](https://github.com/ClemensElflein/OpenMower) | 2WD（YardForce 底盘改装，双轮毂电机） | 差速 | 无 | 成品壳 | 软件 GPL/MIT，文档 CC BY-NC-SA 4.0 | RTK 导航、抬升急停、约 €700 硬件 |
| G2 | [Twisted-Fields/acorn-precision-farming-rover](https://github.com/Twisted-Fields/acorn-precision-farming-rover) | 4WD + 4WS：4 个相同角模块，每角 1 驱动电机 + 1 转向电机 | 4WS | 无 | MIG 焊接铝框 | 未统一声明 | 45V 平台，RP2040 无刷控制器 |
| G3 | [meltoner/agrofelis](https://github.com/meltoner/agrofelis) | 4WD 轮毂电机 + 前双叉转向（2 直线推杆）+ 盘刹 | 前轮转向 | 无（刻意取消） | 20×20 方钢焊接架（7.35 m 料） | 开源（文档全） | 785×992 mm、121 kg、30% 坡、250 kg 载重、轮 Ø440 |
| G4 | [gribot-robotics/gribot_ros](https://github.com/gribot-robotics/gribot_ros) | 农业割草平台（葡萄/果树），机械模型在建 | — | — | — | LGPL/GPL | 仿真实例 + ROS melodic；底盘细节见 gribot.org |
| G5 | [schuhumi/autocut](https://github.com/schuhumi/autocut) | 4WD + 扭腰（kink）转向 | 扭腰 | 无 | DIY | — | 2× 85W 割草电机；2014 年老项目，供拓扑参考 |
| G6 | [farm-ng/amiga-dev-kit](https://github.com/farm-ng/amiga-dev-kit)（官方文档 amiga.farm-ng.com） | 4× 250W 轮毂电机（1:30，36–43V），每轮独立控制器 | skid steer | 无 | 商用平台 | 开源开发套件 | 农业载具，可拖挂/PTO，葡萄园在用 |
| G7 | ROSIN [AgRobIT mowing robot](https://www.rosin-project.eu/ftp/agrobit-mowing-robot)（源码 gitlab.inesctec.pt） | 2 独立驱动轮 + 2 脚轮 | 差速 | 无 | 铝型材平台 | 计划开源 | 陡坡葡萄园割草 ROS 栈 |
| G8 | [ArduPilot Slope Mower](https://discuss.ardupilot.org/t/ardupilot-slope-mower-conversion/121415/21)（社区帖，非仓库） | 4× 24V 250W 轮椅减速电机 + ATV 轮，2× Cytron SmartDuo | skid steer | 无 | 自制焊接钢架 | — | 坡地割草，验证 4 电机滑移可行 |
| G9 | [Twisted Fields](https://github.com/Twisted-Fields) 全系 | Acorn 的硬件 KICAD、感应编码器、控制器固件 | — | — | — | — | 角模块方案的全部配套件开源 |
| G10 | 商用类比 [PCS1000-DM4](https://www.robolodge.com/product/pcs1000-dm4-4wd-atr-platform-with-wheelchair-motors/) | 4× 24V 80rpm 轮椅电机 4WD 平台 | skid steer | — | 成品 | — | 证明“4 减速电机 + skid steer”是成熟商用形态 |
| G11 | GrabCAD [Shore Ranger](https://grabcad.com/library/project-shore-ranger-solar-powered-beach-cleaning-robot-1) | 4×4 + walking beam 悬挂（行走梁） | — | walking beam | 定制 | — | 松软不平地面 4×4 参考 |

## 二、逐项目要点

### G1 OpenMower（2WD 基线，电控优先参考）
- 底盘不改造：成品 YardForce 底盘 2 轮驱动，不满足“4 电机”要求，**底盘方案淘汰**。
- 高价值部分：RTK 导航栈（open_mower_ros）、xESC 电机控制固件、安全机制
  （抬升/碰撞急停、围栏），割草场景可直接借鉴到我们的电控层。
- 来源：https://github.com/ClemensElflein/OpenMower

### G2 Acorn（4WD+4WS，结构不采纳）
- 四个完全相同角模块（各 1 驱动 + 1 转向电机）实现 4WD+4WS，模块化思想值得学；
- 但每角 2 电机 → 全车 8 电机 + 转向反馈，违背 P1（简单可靠）；
- 焊接铝框 vs 我们的 4040 型材：型材更利于个人装配与调整。
- 来源：https://github.com/Twisted-Fields/acorn-precision-farming-rover

### G3 Agrofelis（4WD 无悬挂，参数参考）
- 121 kg 整车、30% 上坡、40% 下坡、250 kg 载重、转径 1.04 m —— 直接可用于
  我们底盘的能力目标校核；
- 无悬挂是明确成本决策，但割草坡地四轮贴地性不足，我们保留前轴摆动；
- 焊接铁架 vs 型材：其成本低但要求焊接设备，与 P2（标准件、易采购装配）冲突。
- 来源：https://github.com/meltoner/agrofelis

### G4 Gribot
- 明确定位“树木、葡萄等作物间割草”，与我们场景重合度最高；
- 目前机械模型在建、软件为主（gazebo + ROS melodic），底盘细节尚未公开到位，
  列为持续跟踪项。
- 来源：https://github.com/gribot-robotics/gribot_ros

### G5 autoCut
- 4WD + 扭腰转向：转向时车身中部扭折，四轮轨迹一致、草面损伤小；
- 但“不关心伤草”的场景下扭腰机构是多余复杂度，被 P1 淘汰；
- 2× 85W 割草电机经验值可作刀盘功率参考。
- 来源：https://github.com/schuhumi/autocut

### G6 farm-ng Amiga
- 4 轮毂电机 + 每轮独立控制器 + skid steer 是当今商用农业机器人主流形态，
  印证“四轮独立驱动、无转向机构”路线；
- 轮毂电机与我们三件套不兼容，但其电机/控制器/线束布局（侧板内藏）可参考。
- 来源：https://amiga.farm-ng.com/docs/hardware/electronics/

### G7 AgRobIT / ROSIN
- 明确面向“陡坡葡萄园割草”的 ROS 栈（INESC TEC），底盘 2WD + 2 脚轮；
- 底盘不满足 4 电机要求；其坡地导航/割草任务层可作为软件参考。
- 来源：https://www.rosin-project.eu/ftp/agrobit-mowing-robot

### G8 ArduPilot Slope Mower（社区实装，最贴近我们的方案）
- 4× 24V 250W 轮椅减速电机 + 全地形轮 + skid steer + 焊接钢架；
- 帖主指出：同侧双电机并联时，一轮悬空会带走同侧另一轮（差速损失），
  因此改用每轴一个驱动器的独立控制 —— 我们四轮四控制器照做；
- 来源：https://discuss.ardupilot.org/t/ardupilot-slope-mower-conversion/121415/21

### G10 PCS1000-DM4（商用类比）
- 4× 24V 80rpm 轮椅电机 + skid steer 已成标准商用平台形态，
  我们 4× 80rpm（12.88 N·m 额定）与之同速档、扭矩更高。
- 来源：https://www.robolodge.com/product/pcs1000-dm4-4wd-atr-platform-with-wheelchair-motors/

### G11 Shore Ranger（walking beam 参考）
- 软地面 4×4 用 walking beam 悬挂保证贴地；与我们“前轴整体摇摆梁”同源
  （都是行走梁思想），证明该悬挂选型方向正确。
- 来源：https://grabcad.com/library/project-shore-ranger-solar-powered-beach-cleaning-robot-1

## 三、GitHub 侧结论

1. 开源界“4 电机底盘”主流两派：轮毂电机直驱（Amiga/Agrofelis/Acorn 角模块）
   与减速电机+轴传动（ArduPilot 坡地割草机、PCS1000 平台）。
2. 满足用户三原则（复用定稿三件套 + 标准件 + 简单可靠）的只有
   “4× 减速电机 + 联轴器 + 传动轴 + 轴承对 + 独立轮，skid steer”一条路线，
   即本项目 v0.15 角模块拓扑；社区 G8 实装验证了它在坡地割草上的可行性。
3. 可吸收的改进全部落在电控（四轮独立控制）、轮胎（宽低压 ATV）、
   能力校核（30% 坡、转径 ~1 m）上，不改变机械骨架。
