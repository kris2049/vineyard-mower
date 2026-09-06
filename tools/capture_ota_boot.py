#!/usr/bin/env python3
"""
抓取 OTA 后的启动/崩溃日志:
  1) 打开串口(后台线程持续读, 打印到 stdout 并存 log)
  2) 用 urllib 把当前 build 的 bin POST 到 /ota 触发升级+重启
  3) 连续捕获 ~25s 串口输出, 用以定位新 app 启动时的 panic/crash 行

用法: 先确保没有别的程序占用串口(关掉 idf.py monitor), 然后:
  . ~/.espressif/python_env/idf6.0_py3.14_env/bin/activate
  python3 tools/capture_ota_boot.py /dev/cu.usbmodemXXXX 192.168.1.4
"""
import sys, os, threading, time, urllib.request

PORT    = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem5B910418201"
IP      = sys.argv[2] if len(sys.argv) > 2 else "192.168.1.4"
ROOT    = os.path.dirname(os.path.abspath(__file__))
FW_DIR  = os.path.normpath(os.path.join(ROOT, "..", "firmware"))
BIN     = sys.argv[3] if len(sys.argv) > 3 else os.path.join(FW_DIR, "build", "vineyard_fw.bin")
LOGFILE = os.path.join(FW_DIR, "ota_boot.log")

import serial

def read_loop(ser):
    out = open(LOGFILE, "w", buffering=1)
    start = time.time()
    while time.time() - start < 25:
        try:
            n = ser.in_waiting
        except Exception:
            break
        if n:
            data = ser.read(n)
            txt = data.decode("utf-8", "replace")
            sys.stdout.write(txt)
            sys.stdout.flush()
            out.write(txt)
        else:
            time.sleep(0.03)
    out.close()

def main():
    if not os.path.exists(BIN):
        print("找不到固件:", BIN); sys.exit(1)
    print(f"打开串口 {PORT} ...")
    ser = serial.Serial(PORT, 115200, timeout=1)
    time.sleep(0.5)
    ser.reset_input_buffer()
    t = threading.Thread(target=read_loop, args=(ser,), daemon=True)
    t.start()
    print(f"POST {BIN} -> http://{IP}/ota")
    data = open(BIN, "rb").read()
    req = urllib.request.Request(f"http://{IP}/ota", data=data,
                                 headers={"Content-Type": "application/octet-stream"})
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            print("OTA resp:", r.read().decode("utf-8", "replace"))
    except Exception as e:
        print("OTA error:", e)
    t.join()
    ser.close()
    print("\n日志已存:", LOGFILE)

if __name__ == "__main__":
    main()
