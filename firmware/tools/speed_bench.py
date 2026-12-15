"""悬空双轮速度环测试。每段停轮后读取 1 kHz 原始数据。"""
import argparse
import csv
from pathlib import Path
import struct
import time
import zlib

import serial

TESTS = dict(l="slow", s="step", f="fast", d="turn", r="ramp",
             a="sine5", b="sine10", c="sine20", e="sine40", j="sine50", x="mixed", g="sine60", h="sine80", i="sine100", m="multi")
# 索引的最低位切换周期表，其余位选择台架 PI 参数。
PROFILES = ["old","fit","old36","fit36","old42","fit42",
            "oldI","fitI","old36I","fit36I","old42I","fit42I","oldHold"]
BLOCK = 480
SAMPLE = struct.Struct("<Iii8h2H")


def wait_line(port, prefix, timeout=12):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = port.readline().decode(errors="replace").strip()
        if line.endswith("FAILED"):
            raise RuntimeError(line)
        if line.startswith(("CPU ","PROFILE","ADC ","SENSOR ","SLACK ","ENTRY ","EPC ","LATCH ","STOP ","BUS ")) or "STS center" in line or "AS5600 " in line or " direction " in line or line.startswith(prefix):
            print(line, flush=True)
        if line.startswith(prefix):
            return line
    raise TimeoutError(prefix)


def read_block(port, index):
    for attempt in range(24):
        if attempt in (8,16):
            time.sleep(.25)
        port.reset_input_buffer()
        port.write(bytes([128 + index]))
        packet = port.read(BLOCK + 4)
        if len(packet) == BLOCK + 4 and zlib.crc32(packet[:-4]) == int.from_bytes(packet[-4:], "little"):
            return packet[:-4]
    raise IOError(f"记录块 {index} 校验失败")


def capture(device, output, tests, idle, sf, fth, tau, warmup, shadow, foc, pi, stats, radio, imu, ab, tune, traffic=False):
    port = serial.Serial(None, 115200, timeout=0.5, exclusive=True)
    port.dtr = port.rts = False
    port.port = device
    with output.open("x", newline="") as stream, port:
        writer = csv.writer(stream)
        if idle:
            writer.writerow("test time_us left_count right_count left_mrad_s right_mrad_s left_age right_age left_dt right_dt imu_age gyro_1e4 bus_mV pitch_1e4".split())
        else:
            writer.writerow(("test", "time_us", "left_count", "right_count", "left_mrad_s", "right_mrad_s",
                         "left_ref", "right_ref", "left_mV", "right_mV", "left_request_mV",
                         "right_request_mV", "bus_mV", "limit_mV"))
        port.rts = True
        time.sleep(0.1)
        port.rts = False
        wait_line(port, "SPEED READY")
        print("profile", idle, sf, fth, tau, warmup, shadow, foc, pi, radio, imu, ab)
        port.write((b"DUN\n" if idle else b"SUN\n" if shadow else b"RUN\n") + bytes([sf, fth, tau // 10, foc, pi, radio, imu//500, ab]))
        wait_line(port, "SPEED READY2")
        try:
            if traffic:
                port.write(b"U")
                wait_line(port, "UART ON")
            if tune is not None:
                slot=PROFILES.index(tune)
                port.write(bytes([ord("P"),slot]))
                if wait_line(port, "TUNE ",2)!=f"TUNE {slot}":
                    raise ValueError("台架参数未确认")
            time.sleep(warmup)
            for key in tests:
                print(TESTS.get(key,"dry120s"), flush=True)
                port.write(key.encode())
                try:
                    header = wait_line(port, "DATA ", 135 if key=="z" else 5)
                    if len(header.split())!=12:
                        raise TimeoutError("short header")
                except TimeoutError:
                    # 只重传当前段的摘要，不再次起动。
                    port.write(b"?")
                    header = wait_line(port,"DATA ",2)
                _, size, crc, *_ = header.split()
                if stats:
                    continue
                port.timeout = 0.12
                data = b"".join(read_block(port, i) for i in range(int(size) // BLOCK))
                port.timeout = 0.5
                if len(data) != 1500 * SAMPLE.size or zlib.crc32(data) != int(crc):
                    raise ValueError(f"数据长度或校验出错，收到 {len(data)} 字节")
                writer.writerows((TESTS[key], *row) for row in SAMPLE.iter_unpack(data))
                stream.flush()
        finally:
            port.write(b"q")
        wait_line(port, "SPEED DONE")
        port.timeout = 1.0
        tail = port.read(2048)
        if tail.strip():
            print(tail.decode(errors="replace"))
            if any(word in tail for word in (b"panic", b"Guru Meditation", b"assert", b"rst:", b"abort")):
                raise RuntimeError("台架任务退出后发生异常")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--tests", default=list(TESTS), nargs="+", choices=TESTS)
    parser.add_argument("--idle", action="store_true", help="禁能，仅采传感器")
    parser.add_argument("--sf", type=int, default=0, choices=range(4))
    parser.add_argument("--fth", type=int, default=0, choices=range(8))
    parser.add_argument("--tau", type=int, default=900, choices=range(100, 2510, 10))
    parser.add_argument("--warmup", type=float, default=0)
    parser.add_argument("--shadow", action="store_true", help="双驱动禁能，运行实际 FOC")
    parser.add_argument("--stats", action="store_true", help="仅输出累计时序")
    parser.add_argument("--foc", type=int, default=10, choices=(10,20))
    parser.add_argument("--pi", type=int, default=1, choices=(1,2,5,10))
    parser.add_argument("--radio", action="store_true", help="开启 Wi-Fi AP 信标")
    parser.add_argument("--imu", type=int, default=0, choices=(0,500,1000))
    parser.add_argument("--ab", action="store_true")
    parser.add_argument("--traffic", action="store_true", help="禁能 120 秒并发出 9600 字节/秒")
    parser.add_argument("--stress",action="store_true",help="强制禁能，连续运行 120 秒")
    parser.add_argument("--tune",choices=PROFILES)
    args = parser.parse_args()
    if args.traffic:
        args.stress = True
    if args.stress:
        args.tests, args.shadow, args.stats, args.idle=["z"],True,True,False
    capture(args.port, args.output, args.tests, args.idle, args.sf, args.fth, args.tau, args.warmup, args.shadow, args.foc, args.pi, args.stats, args.radio, args.imu, args.ab, args.tune, args.traffic)
