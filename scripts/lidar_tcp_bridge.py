#!/usr/bin/env python3
"""YDLIDAR X4 TCP ブリッジ (socat 代替)。要 pyserial。

socat はシリアルポートの DTR/RTS を制御できず、macOS では open 時に
両線がアサートされる。X4 は RTS アサート状態では点群を送信しないため、
socat 経由では応答ヘッダのみ返りスキャンデータが流れない。
本ブリッジは DTR=True (モーター ON) / RTS=False (測距許可) を保証した
上で、TCP クライアント (Docker 内の ydlidar ドライバ等) と双方向中継する。

使い方 (Mac 側):
  python3 scripts/lidar_tcp_bridge.py [--serial /dev/cu.usbserial-0001] [--tcp 9001]

Docker 側 (PTY を作って serial のまま接続):
  socat PTY,link=/tmp/ttyV0,raw,echo=0 TCP:host.docker.internal:9001
  ydlidar params: port=/tmp/ttyV0, baudrate=128000, device_type=0,
                  support_motor_dtr=false (PTY に制御線はないため)
"""
import argparse
import selectors
import socket
import time

import serial

BAUD = 128000
CMD_STOP = bytes([0xA5, 0x65])


def serve(serial_port, tcp_port):
    ser = serial.Serial(serial_port, baudrate=BAUD, timeout=0)
    ser.rts = False  # 測距許可 (アサートすると X4 が点群を出さない)
    ser.dtr = False  # 待機中はモーター停止

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", tcp_port))
    srv.listen(1)
    print(f"[bridge] {serial_port} @ {BAUD} <-> tcp/{tcp_port} 待機中")

    while True:
        conn, addr = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"[bridge] 接続: {addr}")
        ser.reset_input_buffer()
        ser.dtr = True   # モーター ON
        ser.rts = False  # 念のため毎接続で保証
        sel = selectors.DefaultSelector()
        sel.register(conn, selectors.EVENT_READ, "tcp")
        sel.register(ser.fd, selectors.EVENT_READ, "ser")
        try:
            up = down = 0
            last = time.monotonic()
            while True:
                for key, _ in sel.select(timeout=1.0):
                    if key.data == "tcp":
                        buf = conn.recv(4096)
                        if not buf:
                            raise ConnectionResetError
                        ser.write(buf)
                        up += len(buf)
                    else:
                        buf = ser.read(4096)
                        if buf:
                            conn.sendall(buf)
                            down += len(buf)
                now = time.monotonic()
                if now - last >= 10:
                    print(f"[bridge] up {up} B / down {down} B")
                    last = now
        except (ConnectionResetError, BrokenPipeError, OSError):
            print("[bridge] 切断。モーター停止して待機に戻ります")
        finally:
            sel.close()
            conn.close()
            try:
                ser.write(CMD_STOP)
                ser.flush()
                ser.dtr = False  # モーター停止
            except Exception:  # noqa: BLE001
                pass


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--serial", default="/dev/cu.usbserial-0001")
    ap.add_argument("--tcp", type=int, default=9001)
    args = ap.parse_args()
    serve(args.serial, args.tcp)


if __name__ == "__main__":
    main()
