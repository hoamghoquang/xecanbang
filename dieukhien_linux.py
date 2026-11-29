#!/usr/bin/env python3
"""
Dieu khien Xe Can Bang (HC-05) tren Linux + Menu tinh chinh 8 thong so Live qua Bluetooth.

Cach chay:
  1) Ket noi truc tiep Bluetooth RFCOMM qua MAC HC-05 (mac dinh):
       python3 dieukhien_linux.py
       python3 dieukhien_linux.py 00:26:01:03:05:82
  2) Hoac qua cong serial /dev/rfcomm0 (neu da bind bang rfcomm):
       python3 dieukhien_linux.py /dev/rfcomm0

Phim dieu khien:
  W / S / A / D (hoac mui ten) : Tien / Lui / Trai / Phai
  Q / E / C                    : Tien trai (G) / Tien phai (I) / Lui phai (J)
  Z / Y                        : NGAT dong co (Z) / BAT LAI dong co (Y)
  1..8 hoac Tab                : Chon thong so trong menu
  -  va  + (=)                 : Giam / tang thong so dang chon
  0                            : Dat lai tat ca 8 thong so ve mac dinh
  P                            : Luu snapshot Live + 8 thong so vao bt_log.txt
  Space (hoac tha)             : Dung / Can bang (S)
  X / ESC / Ctrl+C             : Thoat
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

MENU_ITEMS = [
    ("1", "1:C",  "1. Tam can bang",    "+-0.1", "Can luc tien / lui"),
    ("2", "2:KP", "2. KP khi chay",     "+-2.0", "Luc giu 2 banh luc chay"),
    ("3", "3:KD", "3. KD khi chay",     "+-0.2", "Giam rung lac luc chay"),
    ("4", "4:KH", "4. KP giu phanh",    "+-2.0", "Luc gong khi tha nut"),
    ("5", "5:SP", "5. Toc do muc tieu", "+-20",  "Toc do chay (200 = 20%)"),
    ("6", "6:DT", "6. Goc nghieng chay","+-0.2", "Goc nghieng toi da luc chay"),
    ("7", "7:BT", "7. Goc phanh nguoc", "+-0.2", "Goc nghieng nguoc luc dung"),
    ("8", "8:DC", "8. Ham khi giu lau", "+-0.2", "Giam goc ti le nghich theo s"),
]

STATE_NAMES = {
    "0": "KHOI_DONG",
    "1": "DANG_CHAY",
    "3": "LOI_MPU",
    "4": "TRE_VONG",
    "5": "LOI_INIT",
    "6": "TAM_DUNG",
    "7": "BAT_DAY",
}


def parse_pairs(line: str) -> dict:
    out = {}
    for token in line.split():
        if "=" in token:
            k, v = token.split("=", 1)
            out[k] = v
    return out


def format_telemetry(line: str):
    m = parse_pairs(line)
    g = lambda k: m.get(k, "?")
    st = STATE_NAMES.get(g("S"), g("S"))
    angle_str = f"HienTai={g('X')} | Dat={g('D')} | Tam={g('C')} | BuTuDong={g('B')} | GocLai={g('K')}"
    motor_str = f"TocDo={g('V')} | TinCanBang={g('H')} | Trai={g('L')} | Phai={g('R')} | KhanCap={g('U')} | {st}"
    return angle_str, motor_str


class BluetoothLink:
    def __init__(self, target: str):
        self.target = target
        self.is_device = target.startswith("/dev/")
        self.sock = None
        self.fd = None

    def open(self):
        self.close()
        if self.is_device:
            fd = os.open(self.target, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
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

    def read_nonblocking(self) -> bytes:
        if self.sock is not None:
            rlist, _, _ = select.select([self.sock], [], [], 0)
            if not rlist:
                return b""
            try:
                return self.sock.recv(128)
            except (BlockingIOError, socket.timeout, OSError):
                return b""
        if self.fd is not None:
            rlist, _, _ = select.select([self.fd], [], [], 0)
            if not rlist:
                return b""
            try:
                return os.read(self.fd, 128)
            except (BlockingIOError, OSError):
                return b""
        return b""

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
    log_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bt_log.txt")

    state = {
        "cmd": "S",
        "extra": [],
        "running": True,
        "status": f"Dang ket noi {target}...",
        "angle": "(cho du lieu goc tu xe...)",
        "motor": "(cho du lieu dong co tu xe...)",
        "values": {
            "1:C": "-1.5", "2:KP": "55.0", "3:KD": "2.8", "4:KH": "62.0",
            "5:SP": "200", "6:DT": "2.0",  "7:BT": "2.2", "8:DC": "0.8",
        },
    }
    lock = threading.Lock()

    def io_worker():
        last_sent = ""
        last_sent_time = 0.0
        err_count = 0
        rx_buf = ""

        while True:
            with lock:
                if not state["running"]:
                    break
                cmd = state["cmd"]
                extras = state["extra"][:]
                state["extra"].clear()

            if not link.is_open():
                with lock:
                    state["status"] = f"Dang ket noi {target}..."
                try:
                    link.open()
                    time.sleep(0.15)
                    err_count = 0
                    last_sent = ""
                    rx_buf = ""
                    link.send_char("?")
                    with lock:
                        state["status"] = f"Da ket noi {target} (OK)"
                except Exception as exc:
                    with lock:
                        state["status"] = f"Cho ket noi {target} ({exc})"
                    link.close()
                    time.sleep(0.8)
                    continue

            for ch in extras:
                try:
                    link.send_char(ch)
                except Exception:
                    err_count += 1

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
                        continue

            chunk = link.read_nonblocking()
            if chunk:
                rx_buf += chunk.decode("ascii", errors="ignore")
                if len(rx_buf) > 512:
                    rx_buf = rx_buf[-256:]
                while "\n" in rx_buf:
                    line, rx_buf = rx_buf.split("\n", 1)
                    line = line.strip()
                    if line.startswith("X="):
                        ang, mot = format_telemetry(line)
                        with lock:
                            state["angle"] = ang
                            state["motor"] = mot
                    elif line.startswith("P "):
                        parsed = parse_pairs(line[2:])
                        with lock:
                            for _, pkey, _, _, _ in MENU_ITEMS:
                                if pkey in parsed:
                                    state["values"][pkey] = parsed[pkey]

            time.sleep(0.01)

        if link.is_open():
            try:
                link.send_char("S")
            except Exception:
                pass
            link.close()

    worker = threading.Thread(target=io_worker, daemon=True)
    worker.start()

    stdin_fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(stdin_fd)
    last_key_time = 0.0
    last_frame = ""
    selected_idx = 0
    note_msg = f"Dang chon {MENU_ITEMS[0][2]} (bam - / + de chinh)"

    motor_killed = False
    unlock_until = 0.0

    # Xoa man hinh va an con tro
    sys.stdout.write("\033[2J\033[?25l")
    sys.stdout.flush()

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
                    unlock_until = now + 0.20
                    with lock:
                        state["cmd"] = "Y"
                    last_key_time = 0.0
                elif key == "\t":
                    selected_idx = (selected_idx + 1) % len(MENU_ITEMS)
                    sel_slot, _, sel_label, _, _ = MENU_ITEMS[selected_idx]
                    with lock:
                        state["extra"].append(sel_slot)
                    note_msg = f"Dang chon {sel_label} (bam - / + de chinh)"
                elif key in ("1", "2", "3", "4", "5", "6", "7", "8"):
                    selected_idx = int(key) - 1
                    _, _, sel_label, _, _ = MENU_ITEMS[selected_idx]
                    with lock:
                        state["extra"].append(key)
                    note_msg = f"Dang chon {sel_label} (bam - / + de chinh)"
                elif key == "0":
                    with lock:
                        state["extra"].append("0")
                    note_msg = "Da dat lai tat ca 8 thong so ve mac dinh!"
                elif key == "-":
                    with lock:
                        state["extra"].append("-")
                    note_msg = f"Giam (-) {MENU_ITEMS[selected_idx][2]}"
                elif key in ("+", "="):
                    with lock:
                        state["extra"].append("+")
                    note_msg = f"Tang (+) {MENU_ITEMS[selected_idx][2]}"
                elif key in ("p", "P"):
                    ts = time.strftime("%H:%M:%S")
                    with lock:
                        v = state["values"]
                        p_dump = (
                            f"Tam={v['1:C']} KP_Chay={v['2:KP']} KD_Chay={v['3:KD']} "
                            f"KP_Giu={v['4:KH']} TocDo={v['5:SP']} GocChay={v['6:DT']} "
                            f"GocPhanh={v['7:BT']} GiamLau={v['8:DC']}"
                        )
                        snap = (
                            f"[{ts}] Lenh={state['cmd']} | Goc: {state['angle']} | DongCo: {state['motor']}\n"
                            f"[{ts}] ThongSo: {p_dump}\n"
                        )
                    try:
                        with open(log_path, "a", encoding="utf-8") as f:
                            f.write(snap)
                        note_msg = f"Da luu Live + 8 thong so vao bt_log.txt ({ts})"
                    except OSError as exc:
                        note_msg = f"Loi luu log: {exc}"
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
                cur_ang = state["angle"]
                cur_mot = state["motor"]
                vals = dict(state["values"])

            try:
                cols = os.get_terminal_size().columns - 1
            except OSError:
                cols = 80
            mode_str = "DA NGAT DONG CO (Bam Y de bat lai)" if motor_killed else cur_cmd

            lines = [
                "\033[36m=================== DIEU KHIEN & MENU TINH CHINH XE CAN BANG =================\033[0m",
                "Lai : W/S/A/D (hoac mui ten), Q/E/C | Z=Ngat | Y=Bat lai | X/ESC=Thoat"[:cols],
                "Menu: 1..8 hoac Tab chon | - giam | + tang | 0=MacDinh | P=Luu bt_log.txt"[:cols],
                "=============================================================================="[:cols],
                f"\033[32m{f'Trang thai : {cur_status}'[:cols]}\033[0m",
                f"Goc xe     : {cur_ang}"[:cols],
                f"Dong co    : {cur_mot}"[:cols],
                "------------------------------------------------------------------------------"[:cols],
                " Chon | Thong so             | Gia tri | Buoc  | Tac dung"[:cols],
                "------+----------------------+---------+-------+------------------------------"[:cols],
            ]
            for i, (_, pkey, label, step, hint) in enumerate(MENU_ITEMS):
                mark = " >>> " if i == selected_idx else "     "
                row = f"{mark} | {label:<20} | {vals.get(pkey, '?'):>7} | {step:<5} | {hint}"[:cols]
                if i == selected_idx:
                    row = f"\033[30;43m{row}\033[0m"
                lines.append(row)
            lines.append("------------------------------------------------------------------------------"[:cols])
            lines.append(f"\033[36m{f'Ghi chu    : {note_msg}'[:cols]}\033[0m")
            cmd_color = "\033[31m" if motor_killed else "\033[33m"
            lines.append(f"{cmd_color}{f'Lenh       : [{mode_str}]'[:cols]}\033[0m")

            frame = "\n".join(lines)
            if frame != last_frame:
                sys.stdout.write("\033[H" + "\n".join(f"\033[K{ln}" for ln in lines))
                sys.stdout.flush()
                last_frame = frame
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\033[?25h\033[0m\n")
        sys.stdout.flush()
        termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_term)
        with lock:
            state["cmd"] = "S"
            state["running"] = False
        worker.join(timeout=1.5)
        print("Da dung xe va ngat ket noi.")


if __name__ == "__main__":
    main()
