# 轴承模型导入目录

把从 CADENAS / TraceParts / GrabCAD / 厂商官网下载、且**已验证几何正确**的
7201B 单列角接触轴承 STEP 放到这里，命名为 `bearing_7201B.step`，然后运行：

```bash
python3 tools/fusion_client.py --file hardware/chassis/fusion_bearing_model.py
```

脚本会自动导入该 STEP，并按 DB（背对背、大端面向外）摆放第二只，形成配对轴承。

## 来源核查记录（2026-11-10）

| 来源 | 结果 |
|---|---|
| step.parts / FreeCAD-library / GitHub | 无 7201/7201B 条目 |
| KOYO partcommunity | Cloudflare 拦截，未获取 |
| Marathon OS `7201-bearing-1`（宣称 10×31.95×32） | **不能用**。实测导入后包围盒 13.3×42.7×42.7 mm，8 颗 Ø8 滚珠、无内孔，与 12×32×10 的 7201B 完全不符，已归档到 `/tmp/bearing_7201B_bogus_marathon.step` 不入库 |
| TraceParts STC-Steyr 7201B / Schaeffler medias | 存在真实条目，但下载需登录或 JS 动态接口，未取到文件 |

结论：当前无可用真实 STEP，`fusion_bearing_model.py` 走**参数化精确建模**路径：
两颗**开式 7201B**（按 FAG 7201-B-XL-TVP 公开尺寸 + 40° 接触角 + TVP 尼龙窗式
保持架），DB 背对背配对、P5 级、轻预紧（12×32×10 ×2，总宽 20 mm，无密封圈）。
日后若拿到厂商 CAD，放回本目录即可自动切换为导入模式。
