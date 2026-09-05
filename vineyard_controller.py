"""
vineyard_controller.py - WiFi remote controller
Usage: python vineyard_controller.py <ESP32_IP>
"""
import socket
import sys
import time
import msvcrt

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.5"
PORT = 8888
speed = 600
last_move_time = 0
HOLD_TIMEOUT = 0.5
sock = None

def connect():
    global sock
    sock = socket.socket()
    sock.settimeout(2)
    sock.connect((HOST, PORT))

def send(cmd):
    try:
        sock.send((cmd + "\n").encode())
    except:
        try:
            sock.close()
        except:
            pass
        connect()
        sock.send((cmd + "\n").encode())

def main():
    global speed, last_move_time
    connect()
    print(f"Connected {HOST}:{PORT}")
    print("W=forward S=back A=left D=right  Space=stop  Q=quit  1/2/3=speed\n")

    while True:
        if msvcrt.kbhit():
            key = msvcrt.getch().decode('utf-8', errors='ignore').lower()

            if key == 'q':
                send("stop")
                print("Quit")
                break
            elif key == 'w':
                send(f"forward {speed}")
                last_move_time = time.time()
            elif key == 's':
                send(f"back {speed}")
                last_move_time = time.time()
            elif key == 'a':
                send(f"left {speed}")
                last_move_time = time.time()
            elif key == 'd':
                send(f"right {speed}")
                last_move_time = time.time()
            elif key == ' ':
                send("stop")
                last_move_time = 0
            elif key == '1':
                speed = 400; print(f"Speed: {speed}")
            elif key == '2':
                speed = 600; print(f"Speed: {speed}")
            elif key == '3':
                speed = 800; print(f"Speed: {speed}")
        else:
            if last_move_time > 0 and (time.time() - last_move_time) > HOLD_TIMEOUT:
                send("stop")
                last_move_time = 0

        time.sleep(0.02)

    sock.close()

if __name__ == "__main__":
    main()
