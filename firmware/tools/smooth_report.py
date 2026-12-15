"""读取本轮实车数据。临时试验镜像将三项 1 kHz 计数随 100 Hz 遥测发回。"""

import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from fixed_report import load
from limit_report import style

ROOT = Path(__file__).resolve().parents[2] / "measurements/2026-12-16-smooth"


def profile(code):
    return [1, 1.25, 1.5, 2, 3, 4, 6, 8][code % 4 + 4 * (code // 24)], [0, 30, 50, 75, 40, 60][code % 24 // 4]


def save(name, cols, rows):
    with (ROOT / name).open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(cols.split())
        for row in rows:
            w.writerow([round(float(v), 4) if isinstance(v, (float, np.floating)) else v for v in row])


def parts(q):
    edges = np.r_[0, np.flatnonzero(np.diff(q["braking"])) + 1, len(q)]
    for a, b in zip(edges, edges[1:]):
        yield profile(int(q["braking"][a])), q[a:b]


def quiet(q):
    t = q["time_us"] * 1e-6
    # 舵机位置改变后不与前几段混用。各档略过切换初段和姿态接管。
    use = (q["mode"] == 1) & (t > t[0] + 3) & (q["left_leg_count"] > 2090) & (q["linear_axis"] == 0)
    i = np.flatnonzero(use[1:] & use[:-1] & (np.diff(t) < 0.05)) + 1
    if len(i) < 100:
        return
    duration = np.diff(t)[i - 1].sum()

    def increment(key):
        return ((q[key][i].astype(int) - q[key][i - 1]) % 65536).sum() / duration

    # 各计数为左右轮平均每拍绝对差的累加或双轮翻转总数，16 位回卷。
    return [
        duration,
        increment("left_leg_permille") * 0.0263 / 1000,
        increment("right_leg_permille") * 0.001,
        increment("integral_mV") * 0.5,
        q["target_mm_s"][i].std(),
        q["speed_mm_s"][i].std(),
        np.rad2deg(q["pitch_urad"][i] * 1e-6).std(),
        np.mean([q[k][i].std() for k in ("left_mV", "right_mV")]),
    ]


def motion(q):
    cmd = q["command_mm_s"]
    changes = np.flatnonzero(np.diff(cmd)) + 1
    if not np.array_equal(cmd[changes], [-93, 0, 93, 0, -109, 109, -109, 0]):
        return
    t = (q["time_us"] - q["time_us"][0]) * 1e-6
    x = (q["left_count"] + q["right_count"]) * (np.pi * 26.3 / 4096)

    def response(k):
        a = changes[k]
        sign = np.sign(cmd[a])
        j = np.flatnonzero((q["body_mm_s"] * sign >= 25) & (t >= t[a]) & (t < t[changes[k + 1]]))
        return (t[j[0]] - t[a]) * 1000 if len(j) else np.nan

    def peak(k, key):
        a = changes[k]
        m = (t >= t[a]) & (t < t[a] + 0.28)
        return np.abs(q[key][m]).max()

    def coast(k):
        a = changes[k]
        m = (t > t[a]) & (t < t[a] + 1.0)
        return np.max((x[m] - x[a]) * np.sign(cmd[a - 1]))

    def mean(fn, ks):
        return np.mean([fn(k) for k in ks])

    result = [
        mean(response, [0, 2]),
        mean(response, [5, 6]),
        mean(coast, [1, 3]),
        mean(lambda k: peak(k, "pitch_rate_mrad_s"), [0, 1, 2, 3]),
        mean(lambda k: peak(k, "pitch_rate_mrad_s"), [5, 6]),
        mean(lambda k: peak(k, "target_mm_s"), [0, 1, 2, 3]),
        mean(lambda k: peak(k, "speed_mm_s"), [0, 1, 2, 3]),
        np.diff(t[changes[0] : changes[-1] + 1]).max() * 1000,
    ]
    return result


def plot(stats, rows):
    style()
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.6), layout="constrained")
    for ax, index, title in zip(
        axes[0], [4, 5], ["轮缘目标每拍变化均值 (mm/s)", "分配后 q 轴电压每拍变化均值 (mV)"]
    ):
        for run, label in [("rtest", "第一轮"), ("rmore", "第二轮")]:
            data = sorted((r[1], r[index]) for r in stats if r[0] == run)
            ax.plot(*zip(*data), "o-", label=label)
        ax.set(title=title, xlabel="零杆平衡 · R 倍率")
        ax.legend()
    for ax, index, title in zip(
        axes[1], [6, 5], ["起停俯仰角速率峰值均值 (rad/s)", "松杆后同向最大轮程均值 (mm)"]
    ):
        data = sorted((r[2], r[index] / (1000 if index == 6 else 1)) for r in rows if r[1] == 6)
        ax.scatter(*zip(*data), s=50, color="#087d75")
        ax.set(title=title, xlabel="R ×6 · 纵向时间常数 (ms)", xticks=sorted({r[0] for r in data}))
    fig.savefig(ROOT / "实车对照.png", dpi=150)
    plt.close(fig)


def main():
    stats = []
    for name in ("rtest", "rmore"):
        for pair, q in parts(load(ROOT / (name + ".csv.gz"))):
            row = quiet(q)
            if row:
                stats.append([name, *pair, *row])
    save(
        "零杆.csv",
        "轮次 R倍率 tau毫秒 秒 轮速目标每拍变化mm每秒 分配每拍变化mV 单轮每秒过零次数 共模目标σ 轮速σ 俯仰σ度 分配σmV",
        stats,
    )
    rows = []
    for file in sorted(ROOT.glob("step*.csv.gz")):
        for pair, q in parts(load(file)):
            row = motion(q)
            if row:
                rows.append([file.name.split(".")[0], *pair, *row])
    # 正式镜像恢复了 braking 字段原义，按实际下发的纵向序列单独复核。
    for file in sorted(ROOT.glob("final*.csv.gz")):
        q = load(file)
        probe = q["action"] == "probe"
        edges = np.flatnonzero(np.diff(np.r_[False, probe, False]))
        for a, b in edges.reshape(-1, 2):
            row = motion(q[a - 1 : b])
            if row:
                rows.append([file.name.split(".")[0], 6, 30, *row])
    save(
        "纵向.csv",
        "轮次 R倍率 tau毫秒 起步ms 换向ms 松杆峰值轮程mm 起停角速率峰值mrad每秒 换向角速率峰值mrad每秒 起停目标峰值mm每秒 起停轮速峰值mm每秒 最大帧间隔ms",
        rows,
    )
    plot(stats, rows)


if __name__ == "__main__":
    main()
