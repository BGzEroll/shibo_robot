"""2026-12-15 实机实验的交互采集器。像素边界仅适用于此次顶摄布置。"""

import csv
import math
import pathlib
import select
import sys
import termios
import time

import serial

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3] / "firmware/tools"))
import ground_run as g

D = pathlib.Path.cwd()
(D / "next").mkdir(exist_ok=True)


def cam():
    with (D / "track.csv").open("rb") as f:
        f.seek(-220, 2)
        a, x, y, n = map(float, f.read().splitlines()[-2].split(b","))
        return time.time() - a, x, y


p = serial.Serial(None, 115200, timeout=0.006, write_timeout=0.2, exclusive=True)
p.dtr = p.rts = False
p.port = "/dev/ttyUSB0"
p.open()
a = termios.tcgetattr(p)
a[2] &= ~termios.HUPCL
termios.tcsetattr(p, termios.TCSANOW, a)
buf = bytearray()

if "--reset" in sys.argv:
    p.rts = True
    time.sleep(0.12)
    p.rts = False
base_read = p.read


class Rx:
    def __call__(self, n):
        data = base_read(n)
        if not ready and data:
            open(D / "next" / "startup", "ab").write(data)
        return data


p.read = Rx()
now = time.monotonic
tx = csv.writer((D / "next/tx.csv").open("a", buffering=1))
s = None
send = 0
last = 0
lastmsg = 0
ready = False
opened = now()


def info():
    print("cam", cam(), "rx", round(now() - last, 3), s, flush=True)


def trial(name, duration):
    global s, send, last
    age, x0, y0 = cam()
    info()
    if not (
        s
        and s.ready()
        and now() - last < 0.09
        and age < 0.4
        and 470 < x0 < 855
        and 130 < y0 < 410
        and (abs(s.pitch_urad) < 85000 if "--assisted" in sys.argv else -570000 <= s.pitch_urad <= -420000)
    ):
        print("decline")
        return
    f = (D / (name + ".csv")).open("x", buffering=1)
    w = csv.writer(f)
    w.writerow(["host_s", "action", "linear_axis", "yaw_axis", *g.Sample._fields])
    t0 = now()
    l0 = s.left_count
    r0 = s.right_count
    axis = yax = 0
    mode = -1
    settle = bal = park = None
    lastprint = send = 0
    action = "ready"
    sit = False
    attempts = 0
    dist = yaw = 0.0
    demo_start = 0
    demo = []
    send_interval = 0.035

    def record(s):
        w.writerow([time.time(), action, axis, yax, *s])

    record(s)
    try:
        while True:
            t = now() - t0
            age, x, y = cam()
            # 下行控制由板端独立看门狗检测。上行遥测短暂中断先撤销运动序列，
            # 不在车还直立时把一次丢帧误作倒伏。
            rx_gap = now()-last
            if rx_gap > .75 or age > 2 or not (315 < x < 881 and 90 < y < 485):
                print("lost", age, x, y, now() - last)
                break
            if select.select([sys.stdin], [], [], 0)[0]:
                cmd = sys.stdin.readline().strip()
                if cmd.startswith("vec ") and bal:
                    _, forward, turn, duration_s = cmd.split()
                    demo = [(float(duration_s), int(forward), int(turn)), (0.6, 0, 0)]
                    demo_start = now()
                    continue
                if cmd in ("reverse", "turn") and bal:
                    demo = {
                        "reverse": [(0.52, 310, 0), (0.95, -310, 0), (0.48, 310, 0), (3, 0, 0)],
                        "turn": [(0.52, 0, -142), (2.0, 0, 0), (0.52, 0, 142), (2.0, 0, 0)],
                    }[cmd]
                    demo_start = now()
                    continue
                if cmd == "traffic":
                    send_interval = 0.014
                    continue
                if cmd == "normal":
                    send_interval = 0.035
                    continue
                if cmd == "coast":
                    demo = []
                    continue
                if cmd.startswith("pulse ") and bal:
                    _, value, sec = cmd.split()
                    demo = [(float(sec), int(value), 0)]
                    demo_start = now()
                    lastx = x
                    origin = dist
                    continue
                if cmd == "park" and bal:
                    duration = now() - bal
                    demo = []
                else:
                    break
            button = g.LB if t < 0.14 else 0
            action = "start" if button else "hold"
            axis = yax = 0
            if t > 3.65 and bal is None:
                print("no balance")
                break
            if bal is not None:
                u = now() - bal
                v = u - duration
                if demo:
                    z = now() - demo_start
                    if not (322 < x < 715 and 147 < y < 426 and abs(yaw) < 0.55):
                        demo = []
                    if len(demo) == 1 and (
                        (
                            demo[0][1] > 0
                            and (x > 610 or dist - origin > max(0.03, (635 - lastx) / 1100 - 0.092))
                        )
                        or (
                            demo[0][1] < 0
                            and (x < 435 or dist - origin < min(-0.035, (420 - lastx) / 1100 + 0.055))
                        )
                    ):
                        demo = []
                    for span, ax, ya in demo:
                        if z < span:
                            axis = ax
                            yax = ya
                            action = "probe"
                            break
                        z -= span
                    else:
                        demo = []
                if v > 0 or park:
                    if not park:
                        park = now()
                        send = 0
                        attempts += 1
                    if park:
                        button = g.PARK_BUTTON if now() - park < 0.14 else 0
                        action = "park"
                    if v > 7:
                        print("park timeout")
                        break
            if (age > .32 or rx_gap > .10) and bal and not park:
                demo = []
                axis = yax = 0
                action = "monitor_hold"
            if now() >= send:
                g.send(p, button, axis, yax)
                send = now() + send_interval
                tx.writerow([time.time(), name, button, axis, yax, send_interval])
            done = False
            for s in g.receive(p, buf):
                last = now()
                record(s)
                l = (s.left_count - l0) * math.tau * 0.0263 / 4096
                r = (s.right_count - r0) * math.tau * 0.0263 / 4096
                dist = (l + r) / 2
                yaw = (r - l) / 0.1142
                if s.mode != mode or last - lastprint > (1.5 if bal else 0.19):
                    print(
                        round(t, 3),
                        s.mode,
                        s.state,
                        round(s.pitch_urad / 17453, 2),
                        s.speed_mm_s,
                        round(dist * 1000),
                        round(yaw, 2),
                        s.left_mV,
                        s.right_mV,
                        s.wheel_late,
                        s.control_max_us,
                        s.left_leg_count,
                        s.right_leg_count,
                        s.left_leg_c,
                        s.right_leg_c,
                        flush=True,
                    )
                    lastprint = last
                    mode = s.mode
                if s.mode == 1 and not bal:
                    bal = last
                if s.mode == 2:
                    sit = True
                if sit and s.mode == 1 and attempts < 3:
                    park = None
                    sit = False
                if not (-(x0 - 315) / 1110 < dist < min(0.16, (885 - x0) / 1100) and abs(yaw) < 0.75):
                    print("range")
                    done = True
                    break
                if t > 0.2 and s.mode == 4:
                    if not settle:
                        settle = last
                    if last - settle > 0.82:
                        print("end", s, flush=True)
                        done = True
                        break
            if done:
                break
    finally:
        action = "stop"
        axis = yax = 0

        class Writer:
            def writerow(self, s):
                record(s)

        g.stop_and_record(p, buf, Writer(), s.time_us)

        f.close()


def push(sec, axis=0):
    global s, last, send
    info()
    age, x0, y0 = cam()
    if s is None or not (
        s.ready()
        and 235 < x0 < 800
        and 145 < y0 < 502
        and age < 0.42
        and now() - last < 0.09
        and -570000 < s.pitch_urad < -420000
    ):
        return
    f = (D / "vRoll.csv").open("a", buffering=1)
    rw = csv.writer(f)
    if not f.tell():
        rw.writerow(["host_s", "action", "linear_axis", "yaw_axis", *g.Sample._fields])
    t = now()
    l = s.left_count
    r = s.right_count
    send = 0
    try:
        while now() - t < sec:
            if now() >= send:
                g.send(p, 4160, 0, axis)
                send = now() + 0.032
            for s in g.receive(p, buf):
                last = now()
                rw.writerow([time.time(), "roll", 0, axis, *s])
                dl = (s.left_count - l) * 0.040345
                dr = (s.right_count - r) * 0.040345
                if (
                    abs(dl - dr) > (83 if axis else 14)
                    or max(dl, dr) > 96
                    or not (-565000 < s.pitch_urad < -435000)
                    or abs(s.speed_mm_s) > 113
                    or (last - t > 0.15 and not s.flags & 1)
                    or (last - t > 0.34 and max(dl, dr) < 3)
                ):
                    print("limit", s, dl, dr)
                    return
            age, x, y = cam()
            if now() - last > 0.1 or age > 0.5 or x > 827 or abs(y - y0) > 47:
                break
    finally:
        g.send(p, g.STOP_BUTTON)
        send = now() + 0.04
        while now() - send < 0.42:
            for s in g.receive(p, buf):
                last = now()
        f.close()
        print("mm", round((s.left_count - l) * 0.040345, 2), round((s.right_count - r) * 0.040345, 2))
        info()


while now() - opened < 5000:
    if now() >= send:
        g.send(p, 0)
        send = now() + 0.04
    for s in g.receive(p, buf):
        last = now()
        if not ready or (last - lastmsg > 6 and not s.ready()):
            info()
            lastmsg = last
            ready = True
    if select.select([sys.stdin], [], [], 0)[0]:
        line = sys.stdin.readline().split()
        if not line or line[0] == "quit":
            break
        if line[0] == "timing" and s and s.mode == 4 and not s.flags & 1:
            p.timeout = 0.08
            with (D / (line[1] + ".raw")).open("wb") as f:
                deadline = now() + 3.2
                while now() < deadline:
                    f.write(p.read(512))
            p.timeout = 0.006
            continue
        if line[0] == "push":
            push(float(line[1]), int(line[2]) if len(line) > 2 else 0)
        elif line[0] == "go":
            trial(line[1], float(line[2]))
        else:
            info()
p.close()
