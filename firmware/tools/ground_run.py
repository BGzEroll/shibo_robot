"""Record the board's 100 Hz UART telemetry. --wait-start accepts roll, start, probe, stop and abort on stdin."""
import argparse
import csv
import math
import re
import select
import struct
import sys
import termios
import time
import zlib
from collections import deque
from pathlib import Path
from typing import NamedTuple

import serial

PACKET = struct.Struct("<2sQi7h2i2hHB2I4B2h2B7hBI")
STOP_BUTTON = 1 << 5
PARK_BUTTON = 1 << 9
ROLL = (1 << 6) | (1 << 12)
LB = 1 << 8
STOP_MODE = 4
BOOT_MODE = 0
BALANCE_MODE = 1
SIT_MODE = 2
WHEELS_ENABLED = 1
HOST_SELECTED = 1 << 3
CAN_ARM = 1 << 4


class Sample(NamedTuple):
    time_us: int
    pitch_urad: int
    pitch_rate_mrad_s: int
    speed_mm_s: int
    yaw_rate_mrad_s: int
    left_mV: int
    right_mV: int
    requested_left_mV: int
    requested_right_mV: int
    left_count: int
    right_count: int
    left_leg_count: int
    right_leg_count: int
    bus_mV: int
    upright_ms: int
    wheel_late: int
    control_max_us: int
    state: int
    mode: int
    phase: int
    flags: int
    left_leg_permille: int
    right_leg_permille: int
    left_leg_c: int
    right_leg_c: int
    command_mm_s: int
    reference_mm_s: int
    body_mm_s: int
    target_mm_s: int
    equilibrium_mrad: int
    error_mm: int
    integral_mV: int
    braking: int

    def ready(self):
        required = HOST_SELECTED | CAN_ARM
        return (self.mode == STOP_MODE and self.flags & required == required
                and not self.flags & WHEELS_ENABLED)


# Raw UART axes, in thousandths. Both directions request 50 mm/s at the board default.
# Each 0.8 s pulse is followed by a zero-input settling interval.
PROBE = (
    (0.8, 169, 0), (4.0, 0, 0),
    (0.8, -169, 0), (4.0, 0, 0),
    (0.8, 0, -164), (4.0, 0, 0),
    (0.8, 0, 164), (4.0, 0, 0),
)


def send(port, buttons, linear_axis=0, yaw_axis=0):
    payload = struct.pack("<H6h", buttons, 0, linear_axis, yaw_axis, 0, 0, 0)
    port.write(b"SR" + payload + bytes([sum(payload) & 255]))


def receive(port, buffer):
    buffer.extend(port.read(port.in_waiting or 1))
    while len(buffer) >= PACKET.size:
        pos = buffer.find(b"SW")
        if pos < 0:
            del buffer[:-1]
            break
        del buffer[:pos]
        if len(buffer) < PACKET.size:
            break
        fields = PACKET.unpack_from(buffer)
        if zlib.crc32(buffer[:PACKET.size - 4]) != fields[-1]:
            del buffer[:1]
            continue
        del buffer[:PACKET.size]
        yield Sample(*fields[1:-1])


def stop_and_record(port, buffer, writer, last_us):
    deadline = time.monotonic() + 1
    next_send = 0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_send:
            send(port, STOP_BUTTON)
            next_send = now + 0.04
        for sample in receive(port, buffer):
            writer.writerow(sample)
            if sample.time_us > last_us and sample.mode == STOP_MODE and not sample.flags & WHEELS_ENABLED:
                print("STOP confirmed by board", flush=True)
                return sample
    raise RuntimeError("no board confirmation of STOP")


def roll_on_rear(port, buffer, writer, last):
    start = time.monotonic()
    next_send = 0
    # 后支撑单次前移，释放后仍由固件确认轮驱动关闭。
    try:
        while time.monotonic() - start < 1.35:
            now = time.monotonic()
            if select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                break
            if now >= next_send:
                send(port, ROLL)
                next_send = now + 0.035
            for last in receive(port, buffer):
                writer.writerow(last)
            if now - start > 0.15 and not last.flags & WHEELS_ENABLED:
                break
    finally:
        stopped = stop_and_record(port, buffer, writer, last.time_us)
    return stopped


def park_on_rear(port, buffer, writer):
    start = time.monotonic()
    next_send = start
    request_time = settled_from = None
    sitting = stopped = False
    while time.monotonic() - start < 3.0:
        now = time.monotonic()
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if not line or line.strip() == "abort":
                raise InterruptedError("rear parking aborted")
        if now >= next_send:
            send(port, PARK_BUTTON if request_time is not None and now - request_time < .14 else 0)
            next_send = now + .04
        for sample in receive(port, buffer):
            writer.writerow(sample)
            if request_time is None and sample.mode == BALANCE_MODE and abs(sample.speed_mm_s) < 100:
                request_time = now
                next_send = now
            if sitting and sample.mode == BALANCE_MODE and sample.flags & WHEELS_ENABLED:
                print("Rear tilt not reached, continuing balance", flush=True)
                return False
            sitting |= sample.mode == SIT_MODE
            stopped = sample.mode == STOP_MODE and not sample.flags & WHEELS_ENABLED
            on_rear = -570000 <= sample.pitch_urad <= -420000
            if sitting and stopped and on_rear and abs(sample.pitch_rate_mrad_s) < 100 and abs(sample.speed_mm_s) < 40:
                if settled_from is None:
                    settled_from = sample.time_us
            else:
                settled_from = None
            if settled_from is not None and sample.time_us - settled_from >= 250000:
                print(f"Parked at {math.degrees(sample.pitch_urad * 1e-6):.1f} deg", flush=True)
                return True
    raise RuntimeError(f"rear parking incomplete, SIT={sitting}, STOP={stopped}")


def record(port, writer, duration, wait_start):
    buffer = bytearray()
    opened = time.monotonic()
    first_frame = last_frame = started = None
    prestart = deque(maxlen=100)
    last = None
    next_send = 0
    saw_boot = False
    balanced_us = None
    waiting = None
    probe_steps = deque()
    step_end = None
    linear_axis = yaw_axis = 0
    try:
        while True:
            now = time.monotonic()
            if now >= next_send:
                changed = step_end is not None and now >= step_end
                if changed:
                    if probe_steps:
                        seconds, linear_axis, yaw_axis = probe_steps.popleft()
                        step_end = now + seconds
                    else:
                        step_end = None
                send(port, LB if started is not None and now - started < 0.12 else 0,
                     linear_axis, yaw_axis)
                if changed:
                    print(f"probe board_us={last.time_us} host_s={time.time():.6f} "
                          f"linear_axis={linear_axis} yaw_axis={yaw_axis}", flush=True)
                next_send = now + 0.04
            for sample in receive(port, buffer):
                if wait_start and started is None:
                    prestart.append(sample)
                else:
                    writer.writerow(sample)
                if last is not None and sample.time_us < last.time_us:
                    raise RuntimeError("board restarted during acquisition")
                last = sample
                last_frame = time.monotonic()
                if first_frame is None:
                    first_frame = last_frame
                if wait_start and started is None and waiting != (sample.ready(), sample.state):
                    waiting = (sample.ready(), sample.state)
                    print("Ready for start" if sample.ready() else
                          f"Waiting, state={sample.state}, pitch={math.degrees(sample.pitch_urad * 1e-6):.1f} deg,"
                          f" VIN={sample.bus_mV / 1000:.2f} V, upright={sample.upright_ms} ms", flush=True)
                if started is not None:
                    if sample.mode == BOOT_MODE and not saw_boot:
                        saw_boot = True
                        print("BOOT confirmed by board", flush=True)
                    if sample.mode == BALANCE_MODE and sample.flags & WHEELS_ENABLED and balanced_us is None:
                        balanced_us = sample.time_us
                        balance_origin = sample
                        print("BALANCE confirmed by board", flush=True)
                    if balanced_us is not None:
                        metres_per_count = 0.0263 * math.tau / 4096
                        left_m = (sample.left_count - balance_origin.left_count) * metres_per_count
                        right_m = (sample.right_count - balance_origin.right_count) * metres_per_count
                        if abs((left_m + right_m) / 2) > 0.15 or abs(right_m - left_m) / 0.1142 > 0.8:
                            raise RuntimeError(f"ground trial drifted, L={left_m:.3f} R={right_m:.3f} m")
                    if (not sample.flags & HOST_SELECTED or (saw_boot and sample.mode == STOP_MODE)
                            or (balanced_us is not None and (sample.mode != BALANCE_MODE
                                or not sample.flags & WHEELS_ENABLED))):
                        raise RuntimeError(f"trial interrupted, state={sample.state}, mode={sample.mode}")
            now = time.monotonic()
            if first_frame is None:
                if now - opened > 40:
                    raise RuntimeError("no telemetry after startup")
            elif now - last_frame > 0.25:
                raise RuntimeError("lost telemetry")
            elif not wait_start and now - first_frame >= duration:
                return
            if started is not None:
                if not saw_boot and now - started > 0.5:
                    raise RuntimeError("board did not enter BOOT")
                if balanced_us is None and now - started > 5:
                    raise RuntimeError("board did not reach BALANCE")
            park_due = (duration is not None and balanced_us is not None
                        and last.time_us - balanced_us >= duration * 1e6)
            if wait_start and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line or line.strip() == "abort":
                    return
                if line.strip() in ("stop", "park"):
                    if balanced_us is None:
                        return
                    park_due = True
                if line.strip() == "probe" and balanced_us is not None and step_end is None:
                    probe_steps.extend(PROBE)
                    step_end = next_send = now
                if line.strip() == "roll" and started is None:
                    if (last and last.ready() and now-last_frame < 0.1
                            and -570000 < last.pitch_urad < -420000):
                        writer.writerows(prestart)
                        prestart.clear()
                        last = roll_on_rear(port, buffer, writer, last)
                        last_frame = time.monotonic()
                    else:
                        print("Roll requires a stationary rear support", flush=True)
                    continue
                if line.strip() == "start" and started is None:
                    if last is None or not last.ready() or now - last_frame > 0.1:
                        print("Start declined by current board state", flush=True)
                    else:
                        writer.writerows(prestart)
                        prestart.clear()
                        started = now
                        next_send = 0
            if park_due:
                if park_on_rear(port, buffer, writer):
                    return
                probe_steps.clear()
                step_end = duration = None
                linear_axis = yaw_axis = 0
                last_frame = time.monotonic()
    finally:
        writer.writerows(prestart)
        if started is not None:
            stop_and_record(port, buffer, writer, last.time_us)


def read_timing(port):
    # 停止发送遥控帧 250 ms 后，普通版恢复文本输出。保持串口打开以免触发复位。
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        line = port.readline().strip()
        if re.fullmatch(rb"VIN=[\d.]+ V pwm_updates=\d+ late=\d+ margin=-?\d+ us pwm_gap=\d+ us right_gap=\d+ us ctrl_max=\d+ us", line):
            cycles = port.readline().strip()
            if re.fullmatch(rb"PWM cycles late=\d+ margin=-?\d+ max=\d+ stale=\d+ pi=\d+ retries=\d+", cycles):
                print(line.decode(), cycles.decode(), sep="\n")
                return
    raise RuntimeError("no complete timing summary from board")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", type=Path, required=True)
    limit = parser.add_mutually_exclusive_group()
    limit.add_argument("--seconds", type=float, default=5,
                       help="capture duration in observe mode, or time to hold BALANCE")
    limit.add_argument("--hold", action="store_true", help="hold BALANCE until stop or an interruption")
    parser.add_argument("--wait-start", action="store_true")
    parser.add_argument("--timing", action="store_true", help="print both PWM counters before closing UART")
    args = parser.parse_args()
    if args.hold and not args.wait_start:
        parser.error("--hold requires --wait-start")
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    port = serial.Serial(baudrate=115200, timeout=0.01, write_timeout=0.2, exclusive=True)
    port.port = args.port
    port.dtr = port.rts = False
    with args.output.open("x", newline="") as output, port:
        attrs = termios.tcgetattr(port.fileno())
        attrs[2] &= ~termios.HUPCL
        termios.tcsetattr(port.fileno(), termios.TCSANOW, attrs)
        writer = csv.writer(output, lineterminator="\n")
        writer.writerow(Sample._fields)
        record(port, writer, None if args.hold else args.seconds, args.wait_start)
        if args.timing:
            read_timing(port)


if __name__ == "__main__":
    main()
