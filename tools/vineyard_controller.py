#!/usr/bin/env python3
"""
vineyard_controller.py - WiFi 遥控 (macOS / Linux, 无需额外依赖)

用法:
    python3 vineyard_controller.py [小车IP]
    默认 IP: 192.168.1.4

按键:
    W / ↑  前进          S / ↓  后退
    A / ←  原地左转       D / →  原地右转
    空格    停止
    1 2 3   速度档 (400/600/800)
    - / =   速度微调 (±50)
    Q / ESC 退出 (会先发停止)

安全逻辑: 按住方向键持续移动; 松开超过 0.4s 自动发 /stop。
画面下方实时显示: 四轮转速 (rps) + Mahony 姿态 (度)。
"""

import curses
import json
import sys
import time
import urllib.error
import urllib.request

DEFAULT_IP = "192.168.1.4"
CMD_TIMEOUT = 0.6          # 单次 HTTP 超时 (秒)
HOLD_TIMEOUT = 0.4         # 松开按键后自动停止的延迟 (秒)
TELE_INTERVAL = 0.25       # 状态/编码器/姿态刷新间隔

# WASD -> 固件 /cmd 动作
ACTIONS = {
    ord('w'): "up",
    ord('W'): "up",
    ord('s'): "down",
    ord('S'): "down",
    ord('a'): "left",
    ord('A'): "left",
    ord('d'): "right",
    ord('D'): "right",
    curses.KEY_UP: "up",
    curses.KEY_DOWN: "down",
    curses.KEY_LEFT: "left",
    curses.KEY_RIGHT: "right",
}
SPEED_PRESET = {ord('1'): 400, ord('2'): 600, ord('3'): 800}


def http_get(path, timeout=CMD_TIMEOUT):
    """GET 小车 HTTP 接口, 返回文本; 失败抛异常"""
    with urllib.request.urlopen(f"http://{CAR_IP}{path}", timeout=timeout) as r:
        return r.read().decode("utf-8", "replace")


def send_cmd(act, speed):
    """发送运动指令, 失败静默 (由界面状态显示离线)"""
    try:
        http_get(f"/cmd?act={act}&spd={speed}", timeout=CMD_TIMEOUT)
        return True
    except Exception:
        return False


def fetch_json(path):
    try:
        return json.loads(http_get(path))
    except Exception:
        return None


def draw_status(stdscr, car_ip, ssid, rssi, online, act, speed, telem):
    """绘制 4 行界面"""
    try:
        stdscr.erase()
        stdscr.addstr(0, 0, "Vineyard Mower - WiFi Remote")
        state = f"online  {ssid} ({rssi} dBm)" if online else "OFFLINE"
        stdscr.addstr(1, 0, f"IP {car_ip}  |  {state}")
        stdscr.addstr(2, 0, f"spd {speed:>4}/1023  |  act {act or 'stop':<6}")
        if telem:
            rps = telem.get("rps") or []
            att = telem.get("att")
            if rps and len(rps) >= 4:
                stdscr.addstr(
                    3, 0,
                    f"FL {rps[0]:6.2f}  RL {rps[1]:6.2f}  "
                    f"FR {rps[2]:6.2f}  RR {rps[3]:6.2f} rps",
                )
            else:
                stdscr.addstr(3, 0, "encoder: --")
            if att:
                stdscr.addstr(
                    4, 0,
                    f"attitude: roll {att.get('roll', 0):6.1f}  "
                    f"pitch {att.get('pitch', 0):6.1f}  "
                    f"yaw {att.get('yaw', 0):7.1f} deg",
                )
        stdscr.addstr(6, 0, "W/S/A/D 或 方向键 移动 | 空格 停 | 1/2/3 档 | -/= 调速 | Q 退出")
        stdscr.refresh()
    except curses.error:
        pass  # 终端太窄时忽略绘制错误


def main_ui(stdscr):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.timeout(20)  # 20ms 轮询按键

    speed = 600
    cur_act = None
    last_move = 0.0
    online = False
    ssid = ""
    rssi = 0
    telem = {}
    last_tele = 0.0

    while True:
        now = time.time()
        key = stdscr.getch()

        if key != -1:
            if key in (ord('q'), ord('Q'), 27):      # q / ESC
                send_cmd("stop", speed)
                break
            elif key == ord(' '):                    # 空格停
                send_cmd("stop", speed)
                cur_act = None
                last_move = 0.0
            elif key in ACTIONS:                     # 方向键/WASD
                cur_act = ACTIONS[key]
                send_cmd(cur_act, speed)
                last_move = now
            elif key in SPEED_PRESET:
                speed = SPEED_PRESET[key]
            elif key in (ord('='), ord('+')):
                speed = min(1023, speed + 50)
            elif key in (ord('-'), ord('_')):
                speed = max(100, speed - 50)

        # 松开方向键(无新按键事件)超过 HOLD_TIMEOUT -> 自动停止
        if cur_act is not None and now - last_move > HOLD_TIMEOUT:
            send_cmd("stop", speed)
            cur_act = None
            last_move = 0.0

        # 周期性刷新遥测
        if now - last_tele >= TELE_INTERVAL:
            last_tele = now
            st = fetch_json("/status")
            if st and st.get("ssid"):
                online = True
                ssid = st["ssid"]
                rssi = st.get("rssi", 0)
            else:
                online = False
            enc = fetch_json("/encoder/data")
            att = fetch_json("/attitude")
            telem = {"rps": (enc or {}).get("rps"), "att": att}

        draw_status(stdscr, CAR_IP, ssid, rssi, online, cur_act, speed, telem)


def main():
    global CAR_IP
    CAR_IP = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_IP
    try:
        curses.wrapper(main_ui)
    except KeyboardInterrupt:
        pass
    print("已退出 (已发送停止指令)")


if __name__ == "__main__":
    main()
