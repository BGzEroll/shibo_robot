"""固定腿后靠起身实测。车载时标分析轮程，主机时标对照俯视红灯横坐标。"""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager


def load(path):
    return np.genfromtxt(path, names=True, delimiter=",", encoding="utf8", dtype=None)


def motion(q):
    t = (q["time_us"] - q["time_us"][0]) * 1e-6
    assert np.all(np.diff(t) > 0)
    x = (q["left_count"] + q["right_count"]) * (np.pi * 26.3 / 4096)
    return t, x - x[0], np.rad2deg(q["pitch_urad"] * 1e-6)


def write(writer, values):
    writer.writerow([round(float(v), 4) if isinstance(v, (float, np.floating)) else v for v in values])


def analyse(q, name, track, summary, moves):
    t, x, a = motion(q)
    mode = q["mode"]
    start = np.flatnonzero(mode == 1)[0]
    end = np.flatnonzero((mode == 4) & (t > t[start]))[0]
    parked = np.any(mode == 2)
    park = np.flatnonzero(mode == 2)[0] if parked else end
    steady = (t >= t[start] + 2) & (t < t[start] + 6)
    assert np.all(q["action"][steady] == "hold")
    if track is None:
        light = [""] * len(t)
    else:
        local = track[(track[:, 0] > q["host_s"][0] - 0.3) & (track[:, 0] < q["host_s"][-1] + 0.3)]
        assert np.all(np.diff(local[:, 0]) > 0)
        light = np.interp(q["host_s"], local[:, 0], local[:, 1])
        # 俯视采集进程断开时保留空白，禁止跨缺口推算位置。
        for i in np.flatnonzero(np.diff(local[:, 0]) > 0.4):
            light[(q["host_s"] > local[i, 0]) & (q["host_s"] < local[i + 1, 0])] = np.nan
    write(
        summary,
        [
            name,
            t[start],
            t[park] - t[start],
            x[: start + 1].min(),
            x[t < t[start] + 3].min(),
            a[steady].mean(),
            a[steady].std(),
            q["speed_mm_s"][steady].std(),
            np.ptp(x[steady]),
            t[end] - t[park] if parked else "",
            a[-1],
            x[-1] - x[park] if parked else "",
            light[park] if parked else "",
            light[-1],
            np.ptp(q["wheel_late"]),
            max(np.diff(t)) * 1000,
            min(q["bus_mV"]),
            max(q["control_max_us"]),
            q["wheel_late"][start] - q["wheel_late"][0],
            np.count_nonzero(q["flags"] & 224),
            len(t),
            (len(t) - 1) / t[-1],
        ],
    )
    if track is None:
        return
    # 输入按真实摇杆边沿分段，回退截到下一次输入、后靠或 4 秒。
    sign = np.sign(q["linear_axis"])
    edges = np.flatnonzero(np.diff(sign) != 0) + 1
    for k, i in enumerate(edges):
        if not sign[i]:
            continue
        j = edges[k + 1]
        stop = min(park, edges[k + 2] if k + 2 < len(edges) else park, np.searchsorted(t, t[j] + 4))
        if sign[j] or j > park:
            stop = j
        part = x[j : stop + 1]
        write(
            moves,
            [
                name,
                t[i],
                t[j] - t[i],
                int(sign[i] * max(abs(q["linear_axis"][i:j]))),
                x[j] - x[i],
                light[j] - light[i],
                t[stop] - t[j],
                np.ptp(part) if stop > j else "",
                x[stop] - x[j] if stop > j else "",
                light[stop] - light[j] if stop > j else "",
            ],
        )
    for value in np.unique(q["yaw_axis"]):
        if value == 0:
            continue
        rows = np.flatnonzero(q["yaw_axis"] == value)
        window = slice(rows[0], np.searchsorted(t, t[rows[-1]] + 1.5))
        angular = q["yaw_rate_mrad_s"][window] * 0.001
        delta = np.diff(t[window]) * (angular[:-1] + angular[1:]) / 2
        print(
            name,
            "转向",
            value,
            "陀螺积分度、轮程mm",
            np.round([np.rad2deg(delta.sum()), x[window][-1] - x[window][0]], 3),
        )
    print(
        name,
        "接管、平衡、停车用时",
        np.round([t[start], t[park] - t[start], t[end] - t[park]], 3),
        "俯仰σ、速度σ",
        np.round([a[steady].std(), q["speed_mm_s"][steady].std()], 3),
    )
    return t, x, a, light


def report(root):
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
    holds = []
    fig, ax = plt.subplots(3, 2, figsize=(13, 9), layout="constrained")
    with (
        (root / "落地统计.csv").open("w", newline="") as f,
        (root / "行驶分段.csv").open("w", newline="") as g,
    ):
        summary = csv.writer(f, lineterminator="\n")
        moves = csv.writer(g, lineterminator="\n")
        summary.writerow(
            [
                "记录",
                "接管s",
                "平衡s",
                "接管前最小轮程mm",
                "起步至接管后3秒最小轮程mm",
                "首窗俯仰均值度",
                "首窗俯仰标准差度",
                "首窗轮速标准差mm每秒",
                "首窗轮程极差mm",
                "后靠至关断s",
                "末俯仰度",
                "后靠轮程mm",
                "后靠灯点x",
                "末灯点x",
                "迟交增量",
                "最大帧间隔ms",
                "最低母线mV",
                "最大控制周期us",
                "接管前迟交",
                "过期标记帧",
                "总帧数",
                "实收Hz",
            ]
        )
        moves.writerow(
            [
                "记录",
                "起点s",
                "持续s",
                "峰值摇杆",
                "轮程mm",
                "灯点位移px",
                "后续窗口s",
                "松杆轮程极差mm",
                "松杆净轮程mm",
                "松杆灯点位移px",
            ]
        )
        analyse(load(root.parent / "2026-12-14-rear-3.csv"), "旧版第三轮", None, summary, moves)
        for i, name in enumerate(("首次", "复测", "中断", "长测", "分块", "计时")):
            q = load(root / (name + ".csv.gz"))
            t, x, a, light = analyse(q, name, track, summary, moves)
            color = ["#007d79", "#c46719", "#869098", "#7553ad", "#0071bb", "#ad4270"][i]
            pick = t < 3
            ax[0, 0].plot(t[pick], a[pick], c=color, label=name)
            ax[1, 0].plot(t[pick], x[pick], c=color)
            ax[2, 0].plot(t, q["wheel_late"] - q["wheel_late"][0], c=color)
            ax[0, 1].plot(t, light, c=color, lw=1)
            if name in ("长测", "分块"):
                start = t[np.flatnonzero(q["mode"] == 1)[0]]
                for lo, hi in ((0, 120), (20, 120), (60, 120)):
                    use = (t >= start + lo) & (t < start + hi)
                    assert t[-1] > start + hi and np.all(q["action"][use] == "hold")
                    holds.append(
                        [
                            name,
                            lo,
                            hi,
                            a[use].mean(),
                            a[use].std(),
                            q["speed_mm_s"][use].std(),
                            np.ptp(x[use]),
                            np.nanmax(light[use]) - np.nanmin(light[use]),
                            np.count_nonzero(np.isnan(light[use])),
                            np.ptp(q["wheel_late"][use]),
                            max(np.diff(t[use])) * 1000,
                        ]
                    )
            if i == 1:
                ax[1, 1].plot(t, q["linear_axis"], c="#747d89")
                ax[2, 1].plot(t, x, c=color)
    for axis, title in zip(
        ax.flat,
        [
            "起身俯仰角 / °",
            "俯视红灯横坐标 / px",
            "起身双轮平均轮程 / mm",
            "复测纵向摇杆 / 千分比",
            "PWM 迟交增量（微秒口径）",
            "复测双轮平均轮程 / mm",
        ],
    ):
        axis.set(title=title, xlabel="时间 / s")
    ax[0, 0].legend(ncol=3, fontsize=9)
    fig.suptitle("固定腿落地实测   |   轮程以起点为零，俯视横坐标含相机延迟和俯仰影响")
    fig.savefig(root / "固定腿实测.png", dpi=145)
    plt.close(fig)
    with (root / "零输入.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            [
                "记录",
                "接管后起点s",
                "终点s",
                "俯仰均值度",
                "俯仰标准差度",
                "速度标准差mm每秒",
                "轮程极差mm",
                "灯点极差px",
                "无俯视帧数",
                "迟交增量",
                "最大帧间隔ms",
            ]
        )
        for row in holds:
            write(writer, row)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    report(parser.parse_args().folder)
