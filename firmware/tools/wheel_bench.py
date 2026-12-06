"""悬空台架轮端扫压。两轮架空后运行本脚本，复位并启动台架专用固件。"""
import argparse
import csv
from pathlib import Path
import time

import serial


def capture(device, output):
    port = serial.Serial(port=None, baudrate=115200, timeout=0.5, exclusive=True)
    port.dtr = port.rts = False
    port.port = device
    with output.open("x", newline="") as stream, port:
        writer = csv.writer(stream)
        writer.writerow(("time_us", "left_mV", "right_mV", "enabled", "bus_V",
                         "left_count", "right_count", "left_mrad_s", "right_mrad_s"))
        port.rts = True
        time.sleep(0.1)
        port.rts = False
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            line = port.readline().decode(errors="replace").strip()
            if line == "BENCH READY":
                port.write(b"RUN\n")
                deadline = time.monotonic() + 150
            elif line.startswith("W,"):
                writer.writerow(line.split(",")[1:])
            elif line == "BENCH DONE":
                return
            elif line.endswith("FAILED"):
                raise RuntimeError(line)
            elif " direction " in line or "STS center" in line:
                print(line, flush=True)
        raise TimeoutError("未收到台架固件的完成标志")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    capture(args.port, args.output)
