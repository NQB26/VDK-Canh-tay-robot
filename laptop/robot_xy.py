#!/usr/bin/env python3
"""Terminal điều khiển STM32F411 bằng USART2 trên Ubuntu, chỉ cần Python 3."""
import argparse
import fcntl
import glob
import math
import os
import re
import select
import sys
import termios
import time
import tty
from contextlib import contextmanager

NUMBER = r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)"


def command(text):
    """Convert the local prompt to one complete ASCII command."""
    text = text.strip().upper()
    if text in ("STATUS", "STOP", "PING", "HELP", "OFF ALL"):
        return text
    if re.fullmatch(r"OFF [1-6]|J[1-6] [+-]?[0-9]{1,3}", text):
        return text
    if text.startswith("XY "):
        text = text[3:].strip()
    fields = [v.strip() for v in text.split(",")] if "," in text else text.split()
    if len(fields) not in (2, 6) or not all(re.fullmatch(NUMBER, v) for v in fields):
        raise ValueError("Nhập X Y bằng mm, ví dụ 255 70. Dùng dấu chấm cho phần thập phân.")
    values = [float(v) for v in fields]
    if any(not math.isfinite(v) or abs(v) > 290 for v in values):
        raise ValueError("Giá trị ngoài giới hạn.")
    if len(values) == 2:
        return "XY " + " ".join(f"{v:.3f}" for v in values)
    if any(not 0 <= v <= 180 for v in values) or not 45 <= values[-1] <= 135:
        raise ValueError("Góc J1–J5 phải trong 0–180°, J6 trong 45–135°.")
    return ",".join(f"{v:.3f}" for v in values)


class Link:
    def __init__(self, fd):
        self.fd = fd
        self.buffer = bytearray()

    def send(self, line):
        data = (line + "\n").encode("ascii")
        if os.write(self.fd, data) != len(data):
            raise OSError("Ghi UART không đủ byte.")

    def read(self, timeout):
        if b"\n" not in self.buffer:
            if not select.select([self.fd], [], [], max(0, timeout))[0]:
                return None
            chunk = os.read(self.fd, 512)
            if not chunk:
                raise OSError("Đã rút cáp UART.")
            self.buffer.extend(chunk)
            if len(self.buffer) > 2048:
                raise OSError("Phản hồi quá dài, kiểm tra baud.")
        if b"\n" not in self.buffer:
            return None
        line, _, rest = self.buffer.partition(b"\n")
        self.buffer = rest
        return line.decode("ascii", errors="replace").strip()

    def request(self, line):
        self.send(line)
        moving = False
        next_keep = 0.0
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            if moving and time.monotonic() >= next_keep:
                self.send("KEEP")
                next_keep = time.monotonic() + 0.12
            reply = self.read(0.04)
            if not reply:
                continue
            if reply.startswith("ERR "):
                return reply
            if line == "PING":
                if reply == "PONG XY1":
                    return reply
                continue
            if line == "STOP":
                if reply.startswith("OK STOP "):
                    return reply
                continue
            if reply == "OK MOVING" and not moving:
                moving = True
                next_keep = time.monotonic() + 0.12
                deadline = time.monotonic() + 12
                print("Đang di chuyển. Nhấn Ctrl+C để dừng.", flush=True)
            elif reply.startswith(("DONE ", "OK ")):
                return reply
        raise TimeoutError("STM32 không phản hồi đúng hạn. Kiểm tra cổng, dây và firmware XY1.")


@contextmanager
def uart(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        original = termios.tcgetattr(fd)
        try:
            tty.setraw(fd, termios.TCSANOW)
            attrs = termios.tcgetattr(fd)
            attrs[2] &= ~(termios.CSTOPB | termios.CRTSCTS | termios.PARENB | termios.CSIZE)
            attrs[2] |= termios.CLOCAL | termios.CREAD | termios.CS8
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSAFLUSH, attrs)
            yield Link(fd)
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, original)
    finally:
        os.close(fd)


def control(link, xy):
    if link.request("PING") != "PONG XY1":
        raise OSError("Không xác nhận được firmware XY1.")
    try:
        print(link.request("STATUS"), flush=True)
        if xy:
            reply = link.request(command(" ".join(xy)))
            print(reply)
            return int(reply.startswith("ERR"))
        print("Nhập X Y (mm) hoặc STATUS, J4 +5, STOP, OFF ALL, HELP, Q. Ctrl+C để dừng.")
        while True:
            try:
                text = input("XY> ").strip()
                if text.upper() in ("Q", "QUIT", "EXIT"):
                    break
                if not text:
                    continue
                line = command(text)
                if line.startswith("OFF ") and input("Đã đỡ tay để tắt PWM? [y/N] ").lower() != "y":
                    continue
                print(link.request(line), flush=True)
            except ValueError as exc:
                print(exc)
            except EOFError:
                break
    finally:
        # No retry of a motion command on an uncertain link.
        print(link.request("STOP"), flush=True)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", "-p", help="Ví dụ /dev/ttyUSB0 hoặc /dev/ttyACM0")
    parser.add_argument("--list", action="store_true", help="Liệt kê cổng nối tiếp")
    parser.add_argument("--xy", nargs=2, metavar=("X", "Y"), help="Đi đến một điểm (mm) rồi thoát")
    args = parser.parse_args()
    if args.list:
        paths = [p for pat in ("/dev/serial/by-id/*", "/dev/ttyUSB*", "/dev/ttyACM*")
                 for p in sorted(glob.glob(pat))]
        print("\n".join(paths) or "Chưa thấy USB–UART.")
        return 0
    if args.xy and not all(re.fullmatch(NUMBER, v) for v in args.xy):
        parser.error("--xy yêu cầu đúng hai số đo bằng mm.")
    if not args.port:
        parser.error("Chọn --port /dev/ttyUSB0 hoặc dùng --list để tìm cổng.")
    try:
        with uart(args.port) as link:
            return control(link, args.xy)
    except KeyboardInterrupt:
        print("\nĐã ngắt chương trình.")
        return 130
    except PermissionError:
        print("Không có quyền mở cổng. Kiểm tra nhóm dialout.", file=sys.stderr)
    except (ValueError, OSError, termios.error) as exc:
        print(f"Lỗi: {exc}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
