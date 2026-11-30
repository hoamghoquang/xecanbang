#!/usr/bin/env python3
"""
Dieu khien Xe Can Bang (HC-05) tren Linux - Realtime, khong can cai them thu vien.

Cach chay:
  1) Ket noi truc tiep Bluetooth RFCOMM qua MAC HC-05 (mac dinh):
       python3 dieukhien_linux.py
       python3 dieukhien_linux.py 00:26:01:03:05:82
  2) Hoac qua cong serial /dev/rfcomm0 (neu da bind bang rfcomm):
       python3 dieukhien_linux.py /dev/rfcomm0

Phim dieu khien:
  W / Mui ten len    : Tien (F)
  S / Mui ten xuong  : Lui (B)
  A / Mui ten trai   : Queo trai (L)
  D / Mui ten phai   : Queo phai (R)
  Q / E / C          : Tien trai (G) / Tien phai (I) / Lui phai (J)
  Z / Y              : NGAT motor (Z) / BAT LAI motor (Y)
  Space (hoac tha)   : Dung / Can bang (S)
  X / ESC / Ctrl+C   : Thoat
"""

import os
import select
import socket
import sys
import termios
import threading
import time
import tty

DEFAULT_TARGET = "00:26:01:03:05:82"
RFCOMM_CHANNEL = 1
KEEPALIVE_SEC = 0.06
RELEASE_TIMEOUT_SEC = 0.22


class BluetoothLink:
    def __init__(self, target: str):
        self.target = target
        self.is_device = target.startswith("/dev/")
        self.sock = None
        self.fd = None

    def open(self):
        self.close()
        if self.is_device:
            fd = os.open(self.target, os.O_RDWR | os.O_NOCTTY)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = termios.B9600
            attrs[5] = termios.B9600
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            self.fd = fd
        else:
            if not hasattr(socket, "AF_BLUETOOTH"):
                raise RuntimeError(
                    "Python khong ho tro AF_BLUETOOTH. Hay dung: "
                    "sudo rfcomm bind 0 " + self.target +
                    " && python3 dieukhien_linux.py /dev/rfcomm0"
                )
            sock = socket.socket(
                socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM
            )
            sock.settimeout(4.0)
            sock.connect((self.target, RFCOMM_CHANNEL))
            sock.settimeout(1.0)
            self.sock = sock

    def is_open(self) -> bool:
        return self.sock is not None or self.fd is not None

    def send_char(self, ch: str):
        data = ch.encode("ascii")
        if self.sock is not None:
            self.sock.sendall(data)
        elif self.fd is not None:
            os.write(self.fd, data)
        else:
            raise OSError("Chua ket noi")

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None


def read_key_nonblocking(timeout: float):
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if not rlist:
        return None
    ch = os.read(sys.stdin.fileno(), 1)
    if not ch:
        return None
    if ch == b"\x1b":
        # Kiem tra xem co phai phim mui ten (ESC [ A/B/C/D) hay phim ESC don
        r2, _, _ = select.select([sys.stdin], [], [], 0.01)
        if r2:
            seq = os.read(sys.stdin.fileno(), 2)
            if seq == b"[A":
                return "UP"
            if seq == b"[B":
                return "DOWN"
            if seq == b"[C":
                return "RIGHT"
            if seq == b"[D":
                return "LEFT"
        return "ESC"
    return ch.decode("latin1", errors="ignore")


def key_to_cmd(key: str):
    if key in ("w", "W", "UP"):
        return "F"
    if key in ("s", "S", "DOWN"):
        return "B"
    if key in ("a", "A", "LEFT"):
        return "L"
    if key in ("d", "D", "RIGHT"):
        return "R"
    if key in ("q", "Q"):
        return "G"
    if key in ("e", "E"):
        return "I"
    if key in ("c", "C"):
        return "J"
    if key == " ":
        return "S"
    return None


def main():
    target = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_TARGET
    link = BluetoothLink(target)

    state = {
        "cmd": "S",
        "running": True,
        "status": f"Dang ket noi {target}...",
    }
    lock = threading.Lock()

    def tx_worker():
        last_sent = ""
        last_sent_time = 0.0
        err_count = 0

        while True:
            with lock:
                if not state["running"]:
                    break
                cmd = state["cmd"]

            if not link.is_open():
                with lock:
                    state["status"] = f"Dang ket noi {target}..."
                try:
                    link.open()
                    time.sleep(0.15)
                    err_count = 0
                    last_sent = ""
                    with lock:
                        state["status"] = f"Da ket noi {target} (OK)"
                except Exception as exc:
                    with lock:
                        state["status"] = f"Cho ket noi {target} ({exc})"
                    link.close()
                    time.sleep(0.8)
                    continue

            now = time.monotonic()
            if cmd != last_sent or (now - last_sent_time) >= KEEPALIVE_SEC:
                try:
                    link.send_char(cmd)
                    last_sent = cmd
                    last_sent_time = now
                    err_count = 0
                except Exception as exc:
                    err_count += 1
                    if err_count >= 3:
                        with lock:
                            state["status"] = f"Mat ket noi, dang noi lai... ({exc})"
                        link.close()
                        time.sleep(0.3)

            time.sleep(0.01)

        if link.is_open():
            try:
                link.send_char("S")
            except Exception:
                pass
            link.close()

    worker = threading.Thread(target=tx_worker, daemon=True)
    worker.start()

    stdin_fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(stdin_fd)
    last_key_time = 0.0
    last_line = ""

    print("==============================================")
    print("  DIEU KHIEN XE CAN BANG (LINUX - HC-05)")
    print("==============================================")
    print("  W / Mui ten len   : Tien (F)")
    print("  S / Mui ten xuong : Lui  (B)")
    print("  A / Mui ten trai  : Trai (L)")
    print("  D / Mui ten phai  : Phai (R)")
    print("  Q / E / C         : Tien trai (G) / Tien phai (I) / Lui phai (J)")
    print("  Z / Y             : NGAT motor (Z) / BAT LAI motor (Y)")
    print("  Space / Tha phim  : Dung / Can bang (S)")
    print("  X / ESC / Ctrl+C  : Thoat")
    print("==============================================")
    print()

    motor_killed = False
    unlock_until = 0.0

    try:
        tty.setcbreak(stdin_fd)
        while True:
            key = read_key_nonblocking(0.02)
            now = time.monotonic()

            if key is not None:
                if key in ("x", "X", "ESC", "\x03"):
                    break
                if key in ("z", "Z"):
                    motor_killed = True
                    with lock:
                        state["cmd"] = "Z"
                    last_key_time = 0.0
                elif key in ("y", "Y"):
                    motor_killed = False
                    unlock_until = now + 0.25
                    with lock:
                        state["cmd"] = "Y"
                    last_key_time = 0.0
                elif not motor_killed:
                    cmd = key_to_cmd(key)
                    if cmd is not None:
                        with lock:
                            state["cmd"] = cmd
                        last_key_time = now if cmd != "S" else 0.0
            else:
                if motor_killed:
                    with lock:
                        state["cmd"] = "Z"
                elif now < unlock_until:
                    with lock:
                        state["cmd"] = "Y"
                else:
                    with lock:
                        cur = state["cmd"]
                    if cur != "S" and (now - last_key_time) >= RELEASE_TIMEOUT_SEC:
                        with lock:
                            state["cmd"] = "S"

            with lock:
                cur_cmd = state["cmd"]
                cur_status = state["status"]

            cmd_str = "Z (DA NGAT MOTOR - bam Y bat lai)" if motor_killed else cur_cmd
            line = f"\rLenh: [{cmd_str}] | {cur_status}"
            if line != last_line:
                sys.stdout.write(line.ljust(78))
                sys.stdout.flush()
                last_line = line
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_term)
        with lock:
            state["cmd"] = "S"
            state["running"] = False
        worker.join(timeout=1.5)
        print("\nDa dung xe va ngat ket noi.")


if __name__ == "__main__":
    main()
