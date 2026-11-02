#!/usr/bin/env python3
"""Send a Python script to the local Fusion CodexBridge.

Examples:
  python3 tools/fusion_client.py --ping
  python3 tools/fusion_client.py --file hardware/chassis/fusion_model.py
  python3 tools/fusion_client.py --code "result = app.version"
"""

import argparse
import json
import os
import socket
import sys


def request(obj, port=8765, host="127.0.0.1", timeout=180):
    payload = (json.dumps(obj, ensure_ascii=False) + "\n").encode("utf-8")
    with socket.create_connection((host, port), timeout=5) as s:
        s.settimeout(timeout)
        s.sendall(payload)
        chunks = []
        while not chunks or not chunks[-1].endswith(b"\n"):
            part = s.recv(65536)
            if not part:
                break
            chunks.append(part)
    raw = b"".join(chunks).decode("utf-8", "replace").strip()
    return json.loads(raw) if raw else {"ok": False, "error": "empty response"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--file", help="Python file to execute inside Fusion")
    ap.add_argument("--code", help="inline Python code to execute")
    ap.add_argument("--ping", action="store_true")
    ap.add_argument("--timeout", type=float, default=180)
    a = ap.parse_args()

    if a.ping:
        obj = {"cmd": "ping"}
    elif a.file:
        obj = {"cmd": "exec_file", "path": os.path.abspath(a.file), "timeout": a.timeout}
    elif a.code is not None:
        obj = {"cmd": "exec", "code": a.code, "timeout": a.timeout}
    else:
        ap.error("use --ping, --file or --code")

    try:
        resp = request(obj, a.port, a.host, a.timeout + 5)
    except Exception as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        return 1
    print(json.dumps(resp, ensure_ascii=False, indent=2))
    return 0 if resp.get("ok") else 2


if __name__ == "__main__":
    sys.exit(main())
