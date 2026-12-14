"""按实收的板上时标分析起身、静止与松杆。"""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from fixed_report import load, motion, write
from matplotlib import font_manager


def moves(q, t, x):
    # 主机摇杆边沿用于跨版本比较。SW 另记控制器实际收到零命令的时刻。
    axis = q["linear_axis"]
    edges = np.flatnonzero(np.diff(np.sign(axis))) + 1
    park = np.flatnonzero(q["mode"] == 2)
    end = park[0] if len(park) else len(t) - 1
    for k, start in enumerate(edges[:-1]):
        j = edges[k + 1]
        if not axis[start] or axis[j] or j >= end:
            continue
        stop = min(end, edges[k + 2] if k + 2 < len(edges) else end, np.searchsorted(t, t[j] + 4))
        if t[stop] - t[j] < 0.5:
            continue
        s = np.sign(axis[start])
        y = (x[j : stop + 1] - x[j]) * s
        peak = np.argmax(y)
        board_coast = delay = lock = lock_error = end_error = ""
        if "command_mm_s" in q.dtype.names:
            falling = np.flatnonzero(
                (q["command_mm_s"][start:stop] != 0) & (q["command_mm_s"][start + 1 : stop + 1] == 0)
            )
            if len(falling):
                r = start + falling[-1] + 1
                board_coast = np.max(s * (x[r : stop + 1] - x[r]))
                delay = (t[r] - t[j]) * 1000
                settled = np.flatnonzero(q["braking"][r:stop] == 0)
                if len(settled):
                    lock = t[r + settled[0]] - t[r]
                    lock_error = q["error_mm"][r + settled[0]]
                    end_error = q["error_mm"][stop]
        yield (
            [
                t[start],
                int(s * max(abs(axis[start:j]))),
                t[j] - t[start],
                s * (x[j] - x[start]),
                t[stop] - t[j],
                y[peak],
                y[-1],
                y[peak] - min(y[peak:]),
                board_coast,
                delay,
                lock,
                lock_error,
                end_error,
                1000 * max(np.diff(t[j - 1 : stop + 1])),
            ],
            t[j : stop + 1] - t[j],
            y,
        )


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
    fig, ax = plt.subplots(2, 2, figsize=(12, 7), layout="constrained")
    with (
        (root / "起身统计.csv").open("w", newline="") as a,
        (root / "松杆统计.csv").open("w", newline="") as b,
    ):
        summary = csv.writer(a, lineterminator="\n")
        release = csv.writer(b, lineterminator="\n")
        summary.writerow(
            [
                "记录",
                "首次制动s",
                "进入平衡s",
                "起步至平衡后三秒最大反向轮程mm",
                "最大轮速mm每秒",
                "起身最高俯仰度",
                "平衡s",
                "俯仰均值度",
                "俯仰标准差度",
                "轮速标准差mm每秒",
                "轮程极差mm",
                "后靠",
                "微秒迟交增量",
                "最大遥测间隔ms",
                "过期帧",
                "主动后靠起点横坐标px",
            ]
        )
        release.writerow(
            [
                "记录",
                "起始s",
                "轴值",
                "持续s",
                "指令段同向轮程mm",
                "窗口s",
                "滑行峰值mm",
                "净滑行mm",
                "峰后回退mm",
                "板端松杆后滑行峰值mm",
                "主机与板端边沿时差ms",
                "板端松杆至位置锁定s",
                "锁定时位置误差mm",
                "窗口末位置误差mm",
                "窗口最大遥测间隔ms",
            ]
        )
        paths = [root.parent / "2026-12-15-fixed" / "复测.csv.gz"]
        paths.extend(
            root / (name + ".csv.gz") for name in ("初版", "重建中断", "重建", "早接管", "早接管复测")
        )
        track = np.loadtxt(root / "俯视坐标.csv.gz", delimiter=",")
        for i, path in enumerate(paths):
            name = path.name.split(".")[0] if i else "上轮复测"
            q = load(path)
            t, x, angle = motion(q)
            start = np.flatnonzero(q["mode"] == 1)[0]
            end = np.flatnonzero((q["mode"] != 1) & (t > t[start]))[0]
            rise = t < t[start] + 3
            window = (t >= t[start] + 2) & (t < t[start] + 6)
            assert np.all(q["linear_axis"][window] == 0)
            speed = q["speed_mm_s"]
            park_x = brake_time = ""
            if i:
                brake_time = t[np.flatnonzero(q["braking"])[0]]
                if q["mode"][end] == 2:
                    gap = abs(track[:, 0] - q["host_s"][end])
                    if min(gap) < 0.2:
                        park_x = track[np.argmin(gap), 1]
            write(
                summary,
                [
                    name,
                    brake_time,
                    t[start],
                    -x[rise].min(),
                    max(abs(speed[rise])),
                    angle[rise].max(),
                    t[end] - t[start],
                    angle[window].mean(),
                    angle[window].std(),
                    speed[window].std(),
                    np.ptp(x[window]),
                    int(q["mode"][end] == 2),
                    np.ptp(q["wheel_late"]),
                    max(np.diff(t)) * 1000,
                    int(np.count_nonzero(q["flags"] & 224)),
                    park_x,
                ],
            )
            c = ["#9a6741", "#a64762", "#aaaaaa", "#0878ae", "#008877", "#6237ac"][i]
            dashed = False
            for row, ts, y in moves(q, t, x):
                write(release, [name, *row])
                if row[1] >= 650 and row[4] >= 3.95:
                    ax[1, 1].plot(
                        ts, y, "--" if dashed else "-", c=c, label=f"{name} {row[1]} / {row[2]:.2f} s"
                    )
                    dashed = not dashed
            if i == 2:
                continue
            j = t < 1.6
            ax[0, 0].plot(t[j], x[j], c=c, label=name)
            ax[1, 0].plot(t[j], angle[j], c=c)
            j = window
            ax[0, 1].plot(t[j] - t[start], speed[j], lw=1, c=c, alpha=0.85)
    for pane, title in zip(
        ax.flat,
        ["起身双轮平均轮程 / mm", "进入平衡后零输入轮速 / (mm/s)", "起身俯仰角 / °", "松杆后相对轮程 / mm"],
    ):
        pane.set(title=title, xlabel="时间 / s")
    ax[0, 0].legend(fontsize=9, ncol=2)
    ax[1, 1].legend(fontsize=8, ncol=1, loc="center right")
    fig.suptitle("固定腿控制实测   |   松杆按主机轴值归零对齐，指令时长不同")
    fig.savefig(root / "行驶与制动.png", dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    report(parser.parse_args().folder)
