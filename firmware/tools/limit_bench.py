"""双轮悬空或禁能测算。同一上电周期内只在停轮后换参数，完整原始数据分块验收。"""

import argparse
import csv
import gzip
import json
import struct
import time
import zlib
from dataclasses import astuple, dataclass
from pathlib import Path

import serial
from speed_bench import BLOCK, SAMPLE, TESTS, read_block, wait_line

TESTS = dict(TESTS, v="bus", y="imu")


@dataclass(frozen=True)
class Tune:
    pi: int = 2
    kl: int = 42
    kr: int = 42
    il: int = 2
    ir: int = 2
    feed: int = 0
    aw: int = 0
    ripple: int = 1
    observer: int = 0
    tau10: int = 90
    predict: int = 1
    dob: int = 0


def plans(group):
    if group in ("rates", "grid"):
        for kp, ki in [(42, 2)] if group == "rates" else [(36, 2), (42, 3), (48, 2), (48, 3)]:
            for rate in [1, 2, 5, 10]:
                yield f"p{rate}k{kp}i{ki}", Tune(rate, kp, kp, ki, ki)
    elif group == "sense":
        yield "low", Tune()
        for kind, tau in [(1, 90), (1, 65), (2, 120), (3, 100), (3, 75), (4, 100), (5, 75)]:
            yield f"o{kind}t{tau}", Tune(observer=kind, tau10=tau)
    elif group == "drive":
        yield "low", Tune()
        for key, args in [
            ("split", {"kl": 45, "kr": 39}),
            ("feed1", {"feed": 1}),
            ("feed2", {"feed": 2}),
            ("feed3", {"feed": 3}),
            ("off", {"ripple": 0}),
            ("noPred", {"predict": 0}),
            ("back", {"aw": 10}),
            ("load20", {"dob": 20}),
            ("load8", {"dob": 8}),
        ]:
            yield key, Tune(**args)
    else:
        for key, args in json.loads(Path(group).read_text()).items():
            yield key, Tune(**args)


HEADER = [
    "test",
    "time_us",
    "left_count",
    "right_count",
    "left_mrad_s",
    "right_mrad_s",
    "left_ref",
    "right_ref",
    "left_mV",
    "right_mV",
    "left_request_mV",
    "right_request_mV",
    "bus_mV",
    "limit_mV",
]


def segment(port, key, stats):
    print(TESTS[key], flush=True)
    port.write(key.encode())
    try:
        header = wait_line(port, "DATA ", 5)
        if len(header.split()) != 12:
            raise TimeoutError("short header")
    except TimeoutError:
        port.write(b"?")
        header = wait_line(port, "DATA ", 2)
    _, size, crc, *_ = header.split()
    if stats:
        return b""
    port.timeout = 0.12
    data = b"".join(read_block(port, i) for i in range(int(size) // BLOCK))
    port.timeout = 0.3
    if len(data) != SAMPLE.size * 1500 or zlib.crc32(data) != int(crc):
        raise ValueError(key)
    return data


def run(args):
    choices = list(plans(args.group))
    header = HEADER
    if args.tests == ["v"]:
        header = HEADER[:10]+["frame_mV", "age_us", "bus_mV", "frames16"]
    elif args.tests == ["y"]:
        header = HEADER[:4]+"ax ay az gx_mrad gy_mrad gz_mrad pitch_1e4 age_us bus_mV right_dt".split()
    if args.reverse:
        choices.reverse()
    args.out.mkdir(parents=True, exist_ok=True)
    port = serial.Serial(None, 115200, timeout=0.3, exclusive=True)
    port.dtr = port.rts = False
    port.port = args.port
    with port:
        port.rts = True
        time.sleep(0.11)
        port.rts = False
        wait_line(port, "SPEED READY")
        print("profile", vars(args), flush=True)
        port.write(
            (b"RUN\n" if args.spin else b"SUN\n")
            + bytes([3, 0, 90, args.foc, 2, args.radio, args.imu // 500, 0])
        )
        wait_line(port, "SPEED READY2", 15)
        if args.tests == ["y"]:
            time.sleep(2 if args.imu else 19)
        try:
            for name, cfg in choices:
                if args.select and name not in args.select:
                    continue
                print("GROUP", name, cfg, flush=True)
                dest = args.out / (name + ".csv.gz")
                raw = bytes(astuple(cfg))
                crc = zlib.crc32(raw)
                port.write(b"K" + raw + struct.pack("<I", crc))
                if wait_line(port, "CONFIG ", 2) != f"CONFIG {crc}":
                    raise ValueError(name)
                if args.stats:
                    for k in args.tests:
                        segment(port, k, True)
                    continue
                with gzip.open(dest, "xt", newline="") as f:
                    writer = csv.writer(f)
                    writer.writerow(header)
                    for k in args.tests:
                        data = segment(port, k, False)
                        writer.writerows((TESTS[k], *r) for r in SAMPLE.iter_unpack(data))
                        f.flush()
        finally:
            port.write(b"q")
        wait_line(port, "SPEED DONE", 3)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("group")
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--spin", action="store_true", help="仅在双轮均已固定悬空时执行实转和对齐")
    p.add_argument("--foc", type=int, choices=(10, 20), default=10)
    p.add_argument("--imu", type=int, choices=(0, 500, 1000), default=0)
    p.add_argument("--radio", action="store_true")
    p.add_argument("--stats", action="store_true", help="只读取时序和计数，跳过原始样本")
    p.add_argument("--reverse", action="store_true")
    p.add_argument("--select", nargs="+")
    p.add_argument("--tests", nargs="+", choices=TESTS, default=["m", "l", "f"])
    args = p.parse_args()
    if set("vy").intersection(args.tests) and len(args.tests)>1:
        p.error("母线和姿态跟踪 v/y 使用独立的记录格式，需单独执行")
    run(args)
