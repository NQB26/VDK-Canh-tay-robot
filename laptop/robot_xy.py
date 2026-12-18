#!/usr/bin/env python3
"""Terminal điều khiển STM32F411 qua USB–UART trên Windows và Ubuntu."""
import argparse
import glob
import math
import re
import sys
import time

try:
    from serial import Serial, SerialException
    from serial.tools import list_ports
except ImportError:
    launcher = "py" if sys.platform == "win32" else "python3"
    sys.exit(f"Thiếu pySerial. Chạy {launcher} -m pip install pyserial==3.5")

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
    def __init__(self, port):
        self.port = port
        self.buffer = bytearray()

    def send(self, line):
        data = (line + "\n").encode("ascii")
        if self.port.write(data) != len(data):
            raise OSError("Ghi UART không đủ byte.")

    def read(self):
        if b"\n" not in self.buffer:
            # A short read timeout lets KEEP run even while STM32 is silent.
            count = min(self.port.in_waiting, 512) or 1
            self.buffer.extend(self.port.read(count))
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
            reply = self.read()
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


def uart(path):
    # pySerial defaults to 8N1, without software or hardware flow control.
    return Serial(port=path, baudrate=115200, timeout=0.04, write_timeout=0.25,
                  exclusive=True)


def show_ports():
    ports = {p.device: p.description for p in list_ports.comports()}
    if sys.platform.startswith("linux"):
        for path in glob.glob("/dev/serial/by-id/*"):
            ports[path] = "USB–UART (by-id)"
    if not ports:
        print("Chưa thấy cổng nối tiếp.")
    for path, description in sorted(ports.items()):
        print(f"{path}  {description}")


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
    parser.add_argument("--port", "-p", help="Ví dụ COM3, /dev/ttyUSB0 hoặc /dev/ttyACM0")
    parser.add_argument("--list", action="store_true", help="Liệt kê cổng nối tiếp")
    parser.add_argument("--xy", nargs=2, metavar=("X", "Y"), help="Đi đến một điểm (mm) rồi thoát")
    args = parser.parse_args()
    if args.list:
        show_ports()
        return 0
    if args.xy and not all(re.fullmatch(NUMBER, v) for v in args.xy):
        parser.error("--xy yêu cầu đúng hai số đo bằng mm.")
    if not args.port:
        parser.error("Dùng --list để tìm cổng rồi chọn --port COM3 hoặc --port /dev/ttyUSB0.")
    try:
        with uart(args.port) as port:
            return control(Link(port), args.xy)
    except KeyboardInterrupt:
        print("\nĐã ngắt chương trình.")
        return 130
    except SerialException as exc:
        print(f"Lỗi UART {args.port}: {exc}", file=sys.stderr)
        print("Kiểm tra tên cổng, cáp và đóng ứng dụng khác đang dùng cổng.", file=sys.stderr)
        if sys.platform.startswith("linux"):
            print("Nếu thiếu quyền, kiểm tra nhóm dialout.", file=sys.stderr)
    except (ValueError, OSError) as exc:
        print(f"Lỗi: {exc}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    # Windows may otherwise use a legacy code page for redirected text.
    if sys.platform == "win32":
        for stream in (sys.stdout, sys.stderr):
            if not stream.isatty() and hasattr(stream, "reconfigure"):
                stream.reconfigure(encoding="utf-8")
    sys.exit(main())
