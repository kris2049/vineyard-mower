#!/usr/bin/env bash
# 网络烧录: 把 idf.py build 产物推送到小车的 /ota 接口
# 用法: tools/ota_flash.sh <小车IP> [固件.bin]
#   默认固件: firmware/build/vineyard_fw.bin
set -euo pipefail

IP="${1:?用法: ./ota_flash.sh <小车IP> [固件.bin]}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW_DIR="$(cd "$SCRIPT_DIR/.." && pwd)/firmware"
BIN="${2:-$FW_DIR/build/vineyard_fw.bin}"

if [ ! -f "$BIN" ]; then
  echo "找不到固件: $BIN (先运行 idf.py build)" >&2
  exit 1
fi

SIZE=$(stat -f%z "$BIN")   # macOS BSD stat; Linux 用 stat -c%s
echo "上传 $BIN ($SIZE bytes) -> http://$IP/ota"
OUT=$(curl -sS -m 120 -H 'Content-Type: application/octet-stream' \
  --data-binary "@$BIN" "http://$IP/ota") || {
    echo "上传失败 (curl 退出码 $?)" >&2
    exit 1
  }
echo "$OUT"
case "$OUT" in
  OK*) echo "✅ 升级成功, 设备重启中 (约 5 秒后可用)" ;;
  *)   echo "❌ 升级失败" >&2; exit 1 ;;
esac
