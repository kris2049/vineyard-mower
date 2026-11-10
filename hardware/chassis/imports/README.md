# 轴承模型导入目录

把从 CADENAS / TraceParts / GrabCAD / 厂商官网下载的 7201B 单列角接触轴承
STEP 文件放到这里，命名为 `bearing_7201B.step`，然后运行：

```bash
python3 tools/fusion_client.py --file hardware/chassis/fusion_bearing_model.py
```

脚本会自动导入该 STEP，并按 DB（背对背、大端面相贴）摆放第二只，形成配对轴承。
若目录里没有 STEP，脚本会生成参数化简化版本（双环 + 尼龙保持架环）。
