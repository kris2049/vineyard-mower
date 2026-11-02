# Fusion 360 CodexBridge

本目录是 Fusion 360 本地桥接 Add-in 的源码。它允许本机外部 Python 客户端
把 Python 代码送进 Fusion 主线程执行，用于参数化建模和检查。

## 安装

把 `CodexBridge/` 整个目录复制到：

```
~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns/
```

重启 Fusion。manifest 中 `runOnStartup: true`，正常情况下会自动启动。
也可以在 **Shift+S → 附加模块** 中手动勾选 Run。

## 使用

```bash
# 检查连接
python3 tools/fusion_client.py --ping

# 在 Fusion 中生成底盘模型
python3 tools/fusion_client.py --file hardware/chassis/fusion_model.py

# 执行内联代码（result 变量会回传）
python3 tools/fusion_client.py --code "result = app.version"
```

## 协议

Add-in 只监听 `127.0.0.1:8765`，每行一个 JSON：

```json
{"cmd":"ping"}
{"cmd":"exec","code":"...","timeout":30}
{"cmd":"exec_file","path":"/absolute/path/script.py","timeout":120}
```

执行代码时可使用：`adsk`、`app`、`ui`、`design`、`root`、`print`。

**安全**：只绑定回环地址；不要把端口暴露到局域网。执行代码拥有当前 Fusion 会话权限。
