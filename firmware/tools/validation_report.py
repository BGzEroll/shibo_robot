"""固定腿整车联调。串口收包、俯视坐标用主机时钟，运动量用板端时标。"""

import argparse
import csv
import gzip
import itertools
import re
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from fixed_report import load, motion, write
from handling_report import moves
from matplotlib import font_manager


def segment(q, t, x, a, j):
    return [
        np.sum(j),
        np.mean(a[j]),
        np.std(a[j]),
        np.std(q["speed_mm_s"][j]),
        np.ptp(x[j]),
        np.ptp(q["wheel_late"][j]),
        np.max(np.diff(t[j])) * 1000,
    ]


def timing(root):
    data = (root / "板端时序.txt").read_text()
    with (root / "时序.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "读数",
                "累计提交",
                "周期迟交",
                "每百万次迟交",
                "微秒迟交",
                "入口不足15us",
                "最差入口us",
                "对应提交us",
                "余量us",
                "回调均值us",
                "快照均值us",
                "回调最大us",
                "PWM最大间隔us",
                "右采样最大间隔us",
                "控制最大间隔us",
                "过期",
                "PI次数",
            ]
        )
        for name, block in re.findall(r"^(v\w+)\n(.*\n.*\n.*)", data, re.MULTILINE):
            vin, cycles, tez = [
                {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", line)} for line in block.splitlines()
            ]
            n = vin["pwm_updates"]
            late = cycles["late"]
            write(
                w,
                [
                    name,
                    n,
                    late,
                    1e6 * late / n,
                    vin["late"],
                    tez["short"],
                    tez["worst"] / 240,
                    (tez["worst"] - cycles["margin"]) / 240,
                    cycles["margin"] / 240,
                    tez["sum"] / n / 240,
                    tez["sync"] / n / 240,
                    cycles["max"] / 240,
                    vin["pwm_gap"],
                    vin["right_gap"],
                    vin["ctrl_max"],
                    cycles["stale"],
                    cycles["pi"],
                ],
            )


def guard(root):
    paths = []
    for folder in ("fixed", "handling", "validation"):
        directory = root.parent / ("2026-12-15-" + folder)
        for path in sorted(directory.glob("*.csv.gz")):
            with gzip.open(path, "rt") as f:
                if "left_count" in f.readline() and "挪车" not in path.name and "Roll" not in path.name:
                    paths.append(path)
    with (root / "起身分界.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "记录",
                "250ms插值轮速mm每秒",
                "区间起点ms",
                "区间终点ms",
                "首次250ms后超限ms",
                "250ms轮程mm",
                "250ms俯仰度",
                "平衡超过3秒",
                "过直立区最低估计车速mm每秒",
                "实收首次触发车速判据ms",
                "触发时轮程mm",
            ]
        )
        for path in paths:
            q = load(path)
            t, x, a = motion(q)
            j = np.flatnonzero(q["flags"] & 1)
            if not len(j):
                continue
            t = (t - t[j[0]]) * 1000
            i = np.searchsorted(t, 250)
            if i >= len(t):
                continue
            violation = np.flatnonzero((t >= 250) & (q["mode"] == 0) & (abs(q["speed_mm_s"]) > 600))
            low = trigger = travel = ""
            if "body_mm_s" in q.dtype.names:
                # 遥测 100 Hz，只对实收帧做判据回放，不推算中止之后的姿态。
                zone = (
                    (q["mode"] == 0)
                    & (q["phase"] == 3)
                    & (q["pitch_urad"] >= -100000)
                    & (q["pitch_urad"] < 40000)
                )
                if zone.any():
                    low = q["body_mm_s"][zone].min()
                    bad = np.flatnonzero(zone & (q["body_mm_s"] < -320))
                    if len(bad):
                        trigger, travel = t[bad[0]], x[bad[0]]
            balanced = np.ptp(t[q["mode"] == 1]) if np.any(q["mode"] == 1) else 0
            write(
                w,
                [
                    path.name.split(".")[0],
                    np.interp(250, t, q["speed_mm_s"]),
                    t[i - 1],
                    t[i],
                    t[violation[0]] if len(violation) else "",
                    np.interp(250, t, x),
                    np.interp(250, t, a),
                    int(balanced > 3000),
                    low,
                    trigger,
                    travel,
                ],
            )


def idle(root):
    pattern = r"I2C l=(\d+) r=(\d+) imu=(\d+) retry=(\d+) lmax=(\d+) imax=(\d+) pub=(\d+)\nIMU t= *(\d+)"
    with (root / "禁能速率.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "记录",
                "时长s",
                "左Hz",
                "右Hz",
                "IMUHz",
                "重试增量",
                "左最大间隔us",
                "IMU最大间隔us",
                "发布延迟最大us",
            ]
        )
        for path in sorted(root.glob("禁能采样*.txt")):
            c = np.array(re.findall(pattern, path.read_text()), dtype=np.int64)
            dt = (c[-1, -1] - c[0, -1]) * 1e-6
            write(w, [path.stem, dt, *((c[-1, :3] - c[0, :3]) / dt), c[-1, 3] - c[0, 3], *c[-1, 4:7]])


def compare(root):
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), layout="constrained")
    for path in sorted(root.glob("v?.csv.gz")):
        q = load(path)
        j = np.flatnonzero(q["flags"] & 1)
        if not len(j):
            continue
        t = (q["time_us"] - q["time_us"][j[0]]) * 0.001
        zone = (q["mode"] == 0) & (q["phase"] == 3) & (t < 400)
        ax[0].plot(t[zone], q["body_mm_s"][zone], label=path.name[:2])
        at = zone & (q["pitch_urad"] >= -100000) & (q["pitch_urad"] < 40000)
        ax[0].scatter(t[at], q["body_mm_s"][at], s=18, color=ax[0].lines[-1].get_color())
    ax[0].axhline(-320, color="#ae3036", lw=1, ls="--")
    ax[0].set(
        title="起身制动阶段的估计车速 · 圆点为接近直立的实收样本",
        ylabel="车身速度 / (mm/s)",
        xlabel="轮端使能后 / ms",
    )
    ax[0].legend(ncol=7, fontsize=9)
    with (root / "时序.csv").open() as f:
        rows = list(csv.reader(f))[1:]
    names = [r[0] for r in rows]
    x = np.arange(len(names))
    ax[1].bar(x - 0.17, [float(r[6]) for r in rows], width=0.34, label="读相位时距装载", color="#23827e")
    ax[1].bar(x + 0.17, [float(r[7]) for r in rows], width=0.34, label="读取至六路提交", color="#d9913b")
    ax[1].set(
        xticks=x, xticklabels=names, title="每组最差一次 PWM 提交的剩余时间和计算耗时", ylabel="时间 / μs"
    )
    ax[1].legend()
    fig.savefig(root / "起身判据与迟交.png", dpi=150)
    plt.close(fig)


def report(root):
    guard(root)
    timing(root)
    font = Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf"
    if font.exists():
        font_manager.fontManager.addfont(str(font))
    plt.rcParams.update(
        {
            "font.family": "Noto Sans CJK SC",
            "axes.unicode_minus": False,
            "axes.grid": True,
            "grid.alpha": 0.2,
            "axes.spines.top": False,
            "axes.spines.right": False,
        }
    )
    track = np.loadtxt(root / "俯视坐标.csv.gz", delimiter=",")
    fig, ax = plt.subplots(2, 2, figsize=(12, 7), layout="constrained")
    summary = [
        (
            "记录",
            "轮端使能s",
            "平衡开始s",
            "保持s",
            "起身反向轮程mm",
            "起身峰速mm每秒",
            "起身最高俯仰度",
            "停车起点px",
            "末帧俯仰度",
            "微秒迟交增量",
            "最大间隔ms",
            "过期样本",
            "母线最低mV",
            "母线最高mV",
            "左右腿起点",
            "左右腿静止",
        )
    ]
    releases = [
        (
            "记录",
            "起始s",
            "轴值",
            "给杆s",
            "顺向轮程mm",
            "回中观察s",
            "峰值mm",
            "净移mm",
            "峰后回退mm",
            "板端滑行mm",
            "边沿差ms",
            "锁位s",
            "锁位误差mm",
            "末误差mm",
            "最大间隔ms",
        )
    ]
    windows = [
        (
            "记录",
            "区段",
            "起点s",
            "终点s",
            "样本",
            "俯仰均值度",
            "俯仰标准差度",
            "轮速标准差mm每秒",
            "轮程极差mm",
            "微秒迟交增量",
            "最大间隔ms",
        )
    ]
    for path in sorted(root.glob("v?.csv.gz")):
        name = path.name[:2]
        q = load(path)
        t, x, a = motion(q)
        mode = q["mode"]
        run = np.flatnonzero(mode == 1)
        engaged = np.flatnonzero(q["flags"] & 1)
        origin = t[engaged[0]] if len(engaged) else ""
        start = duration = px = legs = ""
        end = engaged[-1] if len(engaged) else len(t) - 1
        if len(run):
            i = run[0]
            start = t[i]
            end = np.flatnonzero((mode != 1) & (t > start))[0]
            duration = t[end] - start
            if mode[end] == 2:
                diff = abs(track[:, 0] - q["host_s"][end])
                if diff.min() < 0.2:
                    px = track[np.argmin(diff), 1]

            spans = []
            if duration > 6:
                j = (t >= start + 2) & (t < start + 6)
                assert not np.any(q["linear_axis"][j] | q["yaw_axis"][j])
                spans.append(("接管静止", start + 2, start + 6))
                legs = "/".join(str(int(np.median(q[k + "_leg_count"][j]))) for k in ("left", "right"))
            intervals = np.loadtxt(root / "发令切换.csv", delimiter=",", dtype=str, ndmin=2)
            for b, e in itertools.pairwise(intervals):
                if b[1] == e[1] == name and b[2] == "traffic":
                    u, v = np.interp([float(b[0]) + 0.1, float(e[0]) - 0.1], q["host_s"], t)
                    spans.append(("高频发令", u, v))
            resting = (q["linear_axis"] == 0) & (q["yaw_axis"] == 0) & (mode == 1)
            edges = np.flatnonzero(np.diff(np.r_[False, resting, False])).reshape(-1, 2)
            b, e = max(edges, key=lambda p: t[p[1]] - t[p[0]])
            if t[e] - t[b] > 12:
                spans.append(("最长静置去前4秒", t[b] + 4, t[e]))
            for label, b, e in spans:
                j = (t >= b) & (t < e)
                windows.append([name, label, b, e, *segment(q, t, x, a, j)])
            for row, ts, y in moves(q, t, x):
                releases.append([name, *row])
                if row[1] >= 650:
                    ax[1, 1].plot(ts, y, label=f"{name} +{row[1]} / {row[2]:.2f} s")
        rise = t <= min(start + 3, t[end]) if len(run) else np.ones(len(t), dtype=bool)
        initial = "/".join(str(q[k + "_leg_count"][0]) for k in ("left", "right"))
        summary.append(
            [
                name,
                origin,
                start,
                duration,
                -x[rise].min(),
                np.max(abs(q["speed_mm_s"][rise])),
                a[rise].max(),
                px,
                a[-1],
                np.ptp(q["wheel_late"]),
                np.max(np.diff(t)) * 1000,
                np.count_nonzero(q["flags"] & 224),
                q["bus_mV"].min(),
                q["bus_mV"].max(),
                initial,
                legs,
            ]
        )
        if not len(engaged):
            continue
        j = rise & (t >= origin) & (t - origin < 1.35)
        for pane, signal in zip([ax[0, 0], ax[0, 1], ax[1, 0]], [x, a, q["speed_mm_s"]]):
            pane.plot(t[j] - origin, signal[j], "-" if px != "" else "--", label=name)
    for filename, rows in zip(("起身", "松杆", "保持"), (summary, releases, windows)):
        with (root / (filename + ".csv")).open("w", newline="") as f:
            w = csv.writer(f, lineterminator="\n")
            for row in rows:
                write(w, row)
    for pane, title in zip(
        ax.flat, ["双轮平均轮程 / mm", "俯仰角 / °", "轮速 / (mm/s)", "正向短推松杆后的轮程 / mm"]
    ):
        pane.set(title=title, xlabel="轮端使能后 / s" if pane != ax[1, 1] else "上位机回中后 / s")
    ax[0, 0].legend(ncol=3, fontsize=8)
    ax[1, 1].legend(fontsize=8)
    fig.savefig(root / "起身与制动.png", dpi=150)
    plt.close(fig)
    compare(root)
    idle(root)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    report(parser.parse_args().root)
