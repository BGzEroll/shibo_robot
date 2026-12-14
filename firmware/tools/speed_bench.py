"""悬空双轮速度环测试。每段停轮后读取 1 kHz 原始数据。"""
import argparse
import csv
from pathlib import Path
import struct
import time
import zlib

import serial

TESTS = dict(l="slow", s="step", f="fast", d="turn", r="ramp",
             a="sine5", b="sine10", c="sine20", e="sine40", x="mixed")
BLOCK = 480
SAMPLE = struct.Struct("<Iii8h2H")


def wait_line(port, prefix):
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        line = port.readline().decode(errors="replace").strip()
        if line.endswith("FAILED"):
            raise RuntimeError(line)
        if " direction " in line or line.startswith(prefix):
            print(line, flush=True)
        if line.startswith(prefix):
            return line
    raise TimeoutError(prefix)


def read_block(port, index):
    for _ in range(15):
        port.reset_input_buffer()
        port.write(bytes([128 + index]))
        packet = port.read(BLOCK + 4)
        if len(packet) == BLOCK + 4 and zlib.crc32(packet[:-4]) == int.from_bytes(packet[-4:], "little"):
            return packet[:-4]
    raise IOError(f"记录块 {index} 校验失败")


def capture(device, output, tests):
    port = serial.Serial(None, 115200, timeout=0.5, exclusive=True)
    port.dtr = port.rts = False
    port.port = device
    with output.open("x", newline="") as stream, port:
        writer = csv.writer(stream)
        writer.writerow(("test", "time_us", "left_count", "right_count", "left_mrad_s", "right_mrad_s",
                         "left_ref", "right_ref", "left_mV", "right_mV", "left_request_mV",
                         "right_request_mV", "bus_mV", "limit_mV"))
        port.rts = True
        time.sleep(0.1)
        port.rts = False
        wait_line(port, "SPEED READY")
        port.write(b"RUN\n")
        wait_line(port, "SPEED ALIGNED")
        for key in tests:
            print(TESTS[key], flush=True)
            port.write(key.encode())
            _, size, crc, *_ = wait_line(port, "DATA ").split()
            port.timeout = 0.12
            data = b"".join(read_block(port, i) for i in range(int(size) // BLOCK))
            port.timeout = 0.5
            if len(data) != 1500 * SAMPLE.size or zlib.crc32(data) != int(crc):
                raise ValueError(f"数据长度或校验出错，收到 {len(data)} 字节")
            writer.writerows((TESTS[key], *row) for row in SAMPLE.iter_unpack(data))
            stream.flush()
        port.write(b"q")
        wait_line(port, "SPEED DONE")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--tests", default=list(TESTS), nargs="+", choices=TESTS)
    args = parser.parse_args()
    capture(args.port, args.output, args.tests)
