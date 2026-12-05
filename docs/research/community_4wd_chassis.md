# 社区/论坛侧调研：4 电机割草底盘方案（葡萄园场景）

日期：2026-11-17
调研范围：ArduPilot 论坛、Society of Robots、DigiKey 论坛、Hackaday、ROSIN/AgRobIT、
各开源农业机器人项目的官方文档与厂商公开资料。
面向场景：欧美葡萄园割草（行内/行间割草，只看草是否被割掉、不要求草面质量）。

## 一、候选清单

| # | 项目 | 驱动拓扑 | 悬挂 | 底盘材料 | 尺寸/重量 | 来源 |
|---|---|---|---|---|---|---|
| C1 | ArduPilot Slope Mower Conversion | 4× 24V 250W 轮椅有刷减速电机 + 全地形轮，skid steer，2× Cytron SmartDuo 控制器 | 无 | 自制焊接钢架 | — | https://discuss.ardupilot.org/t/ardupilot-slope-mower-conversion/121415/21 |
| C2 | Society of Robots 4WD 割草机讨论 | 4 轮差速驱动（每侧两轮并联），爬坡割草 | 无 | 未定 | — | https://www.societyofrobots.com/robotforum/index.php?topic=17132.0 |
| C3 | DigiKey 葡萄园机器人需求贴 | 4 电机，载重 250 磅 + 电池上下坡 | — | — | — | https://forum.digikey.com/t/field-robot-for-vineyards/3592 |
| C4 | farm-ng Amiga | 4× 250W 轮毂电机（1:30，36–43V，每轮独立控制器），skid steer | 无（刚性） | 钢管/工业型材，侧板容纳控制器 | 载具平台，可拖挂/PTO | https://amiga.farm-ng.com/docs/hardware/electronics/ |
| C5 | Agrofelis | 4WD 轮毂电机（无机械传动链）+ 前双叉转向（2 个直线推杆），盘刹 | 无（明确放弃悬挂以降成本） | 20×20 方钢条焊接框架（7.35 m） | 785×992 mm，121 kg，30% 坡，250 kg 载重 | https://github.com/meltoner/agrofelis |
| C6 | Naio Oz（商用参考） | 四轮驱动、4× 110W 电动轮毂电机，24V | 无 | — | 约 150 kg 级，行间除草 | https://www.pleinchamp.com/actualite/machinisme~naio-technologies-commercialise-son-100eme-robot-oz |
| C7 | VineScout（EU H2020 葡萄园机器人） | 4 个轮毂电机，每轮带独立悬挂 | 4 独立悬挂 | — | 24V 供电，行内导航 | https://investigacion.unirioja.es/documentos/603618dcd700765ec201af64/f/60362b47d700765ec201af65.pdf |
| C8 | Twisted Fields Acorn | 4 个相同角模块（每角 1 驱动电机 + 1 转向电机），4WD+4WS | 无 | MIG 焊接铝框 | 精准农业 rover | https://github.com/Twisted-Fields/acorn-precision-farming-rover |
| C9 | AgRobIT（ROSIN，陡坡葡萄园割草） | 2 独立驱动轮 + 2 脚轮（2WD，非 4 电机，仅作对照） | 无 | 铝型材平台 | 陡坡葡萄园割草 ROS 栈 | https://www.rosin-project.eu/ftp/agrobit-mowing-robot |
| C10 | autoCut（Hackaday） | 四轮驱动 + 扭腰转向，2× 85W 割草电机 | 无 | DIY | 参考早期方案 | http://dev.hackedgadgets.com/2014/08/11/autocut-robot-lawn-mower/ |

## 二、关键结论（社区共识）

1. **4 独立电机最普遍的两条路线**
   - 轮毂/轮边电机直驱轮（C4 Amiga、C5 Agrofelis、C6 Oz、C7 VineScout）：无传动轴/联轴器/轴承座，
     零件最少，但电机+轮组通常是定制或专用采购件，与我们已定稿的三件套
     （电机 + 梅花联轴器 + 7201B 轴承对）不兼容。
   - 减速电机 + 轴传动（C1 轮椅电机方案）：电机固定在车架/支架上，与我们的三件套
     结构同源，但 C1 用的是轮椅轮电机成品，非我们这种电机+联轴器+轴承座+独立轮毂的链路。

2. **转向方式**
   - 割草类 4 电机底盘几乎全部选 skid steer（差速滑移），零转向机构，最简单。
   - 需要窄行原地掉头的用 4WS（C8）或双叉转向（C5），复杂度明显上升。
   - 葡萄园行宽 1.5–2.2 m，行间掉头用 skid steer 足够，不必上转向机构。

3. **悬挂**
   - 社区低成本方案普遍"无悬挂"（C4/C5/C8），靠宽低压胎/地形适应性硬抗；
   - 有悬挂的方案是每轮独立悬挂（C7 VineScout），比整体摆动轴复杂；
   - 农业机械通用做法（拖拉机式割草机）是前轴整体摆动 + 后轴固定（三点支撑），
     这正是我们 v0.15 采用的方案，属于简单可靠的主流选择。

4. **功率与地形经验值**（用于校核我们的 24V 100W×4 配置）
   - Naio Oz：4× 110W 即可在田间行间持续作业（除草、比割草轻载）。
   - Amiga：4× 250W 面向 44V 平台、载具级载荷。
   - Agrofelis：峰值总 1000W、30% 坡、250 kg 载重。
   - 我们 4× 100W + 1:50 + 80rpm + 12.88 N·m（峰值 38.64 N·m）介于 Oz 与 Amiga 之间，
     用于 30 kg 级割草机在 30% 坡上是足够的（详见 DESIGN.md 参数核算）。

5. **标准件倾向**：社区成功项目普遍强调可采购性——轮椅电机、型材、ATV 轮胎、
   成品控制器（Cytron/Sabertooth）都是直接买成品。我们的原则（标准件 + 复用三件套）
   与社区主流一致。

## 三、对后续筛选的影响

- 排除轮毂电机类方案（C4/C5/C6/C7/C8 的原装集成方式）作为"直接复刻"对象，
  因为其核心零件不可复用于我们的三件套；但保留其底盘几何与悬挂经验。
- C1 的"减速电机 + 独立轴 + 轮"结构与我们角模块同构，证明我们链路选择合理。
- skid steer + 前轴摆动 + 后轴固定的组合在社区与农机界都有充分先例，
  维持 v0.15 方案不变，只吸收：宽低压轮胎、前轴摆角限位、整车离地/重心参数。
