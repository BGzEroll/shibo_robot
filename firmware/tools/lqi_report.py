"""按主控实收样本计算各次固定腿试车的响应、回零和漂移。"""

import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from fixed_report import load
from limit_report import style

ROOT = Path(__file__).resolve().parents[2] / "measurements" / "2026-12-15-lqi"


def table(file, cols, rows):
    with (ROOT / file).open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(cols.split())
        for row in rows:
            w.writerow([round(float(v), 4) if isinstance(v, (float, np.floating)) else v for v in row])


def analyze(p):
    q = load(p)
    t = q["time_us"] * 1e-6
    on = np.flatnonzero(q["flags"] & 1)
    t -= t[on[0]]
    x = (q["left_count"] + q["right_count"]) * (np.pi * 26.3 / 4096)
    x -= x[0]
    tilt = q["pitch_urad"] * 0.00005729578
    v = q["speed_mm_s"]
    yaw = q["yaw_rate_mrad_s"]
    active = q["mode"] == 1
    i = np.flatnonzero(active)
    name = p.name.split(".")[0]
    if len(i) == 0:
        return [name, np.nan, 0, -x.min(), tilt.max(), tilt[-1]], [], None
    ax = q["linear_axis"]
    az = q["yaw_axis"]
    cmd = np.flatnonzero((ax != 0) | (az != 0))
    start = t[i[0]]
    quiet = active & (t > start + 2) & (t < (t[cmd[0]] if len(cmd) else t[i[-1]]))
    stats = [
        name,
        start,
        t[i[-1]] - start,
        -x[t < start + 0.2].min(),
        tilt[t < start].max(),
        tilt[-1],
        int((q["mode"] == 2).any()),
        int(q["wheel_late"][-1] - q["wheel_late"][0]),
        np.diff(t).max() * 1000,
    ]
    if quiet.any():
        stats.extend([np.ptp(t[quiet]), tilt[quiet].std(), v[quiet].std(), np.ptp(x[quiet])])
    steps = []
    edges = np.flatnonzero((np.diff(ax) != 0) | (np.diff(az) != 0)) + 1
    for j, (a, b) in enumerate(zip(edges, edges[1:])):
        if not ax[a] and not az[a]:
            continue
        c = edges[j + 2] if j + 2 < len(edges) else i[-1]
        if ax[b] or az[b]:
            c = b
        c = max(b, min(c, np.searchsorted(t, t[b] + 2)))
        sign = np.sign(ax[a] or -az[a])
        y = sign * (v if ax[a] else yaw)
        response = np.flatnonzero(y[a:c] > (25 if ax[a] else 60))
        steps.append(
            [
                name,
                t[a],
                ax[a],
                az[a],
                t[b] - t[a],
                (t[a + response[0]] - t[a]) * 1e3 if len(response) else np.nan,
                v[a:c].min(),
                v[a:c].max(),
                yaw[a:c].min(),
                yaw[a:c].max(),
                x[b] - x[a],
                x[c - 1] - x[b] if c > b else np.nan,
            ]
        )
    return stats, steps, (q, t, x, tilt)


def main():
    style()
    rows, steps = [], []
    for p in sorted(ROOT.glob("*.csv.gz")):
        if not p.name[0].isascii():
            continue
        row, segments, data = analyze(p)
        rows.append(row)
        steps.extend(segments)
        if not data:
            continue
        q, t, x, tilt = data
        fig, axes = plt.subplots(4, 1, figsize=(12, 7), sharex=True, layout="constrained")
        for ax, k, v, label in zip(
            axes,
            ["command_mm_s", "equilibrium_mrad", None, "yaw_axis"],
            [q["speed_mm_s"], tilt, x, q["yaw_rate_mrad_s"]],
            ["轮速 (mm/s)", "俯仰 (°)", "轮程 (mm)", "偏航 (mrad/s)"],
        ):
            ax.plot(t, v, lw=1, label=label)
            ax.set_ylabel(label)
            if k:
                y = q[k]
                if k == "equilibrium_mrad":
                    y = np.rad2deg(y * 0.001)
                if k == "yaw_axis":
                    y = -2000 * np.sign(y) * np.maximum(abs(y) - 50, 0) / 950
                ax.plot(t, y, lw=0.95, label="估计平衡角" if k == "equilibrium_mrad" else "指令")
                ax.legend(ncol=2, fontsize=8, loc="upper right")
        axes[-1].set_xlabel("首个使能样本后 (秒)")
        fig.suptitle(row[0] + " · 纵向与差动实测")
        fig.savefig(ROOT / (row[0] + ".png"), dpi=130)
        plt.close(fig)
    table(
        "实车.csv",
        "试次 起身秒 平衡秒 起身后退mm 起身峰值度 末角度 后靠 微秒迟交增量 最大帧间隔ms 初始静止秒 俯仰σ 轮速σ 轮程峰峰mm",
        rows,
    )
    table(
        "操纵.csv",
        "试次 时刻 纵向 偏航 持续秒 首次响应ms 最低轮速 最高轮速 最低偏航 最高偏航 持杆轮程mm 回零两秒净轮程mm",
        steps,
    )


if __name__ == "__main__":
    main()
