"""复算双轮台架的阶跃、斜坡、扫频指标，可选输出实测图。"""
import argparse
import csv
import gzip
from pathlib import Path

import numpy as np


def load(path):
    traces = {}
    with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as f:
        for row in csv.DictReader(f):
            key = row.pop("test")
            traces.setdefault(key, []).append(row)
    return {key: {col: np.array([float(r[col]) for r in rows]) for col in rows[0]}
            for key, rows in traces.items()}


TONES = (5,10,20,30,40,50,60,80,100)


def align_command(q):
    # 旧台架同拍记录提交目标；新台架记录上一拍已被执行器接收的目标。
    # 由阶跃边沿判断，原始数据不变。三角轨迹第一个目标为零。
    for side in ('left','right'):
        ref=q[side+'_ref']
        if ref[100]==0 and (abs(ref[101])>60 or (ref[101]==0 and abs(ref[102])==60)):
            q[side+'_ref']=np.r_[ref[1:],0]


def report(data):
    for name, q in data.items():
        align_command(q)
        t = (q["time_us"] - q["time_us"][0]) * 1e-6
        assert len(t) == 1500 and np.all(np.diff(t) > 0)
        print(f"{name:7}  最大周期 {np.diff(q['time_us']).max():.0f} us")
        for side in ("left", "right"):
            speed = q[side + "_mrad_s"] * .001
            position = q[side + "_count"] * (2 * np.pi / 4096)
            ref = q[side + "_ref"] * .001
            assert np.all(np.abs(q[side + "_mV"]) <= q["limit_mV"])
            if name=="multi":
                print(f"  {side:5} 多频跟踪 RMS {np.mean((ref[400:1200]-speed[400:1200])**2)**.5:.3f} rad/s")
            elif name.startswith("sine"):
                # 最后 0.8 s 包含整数个周期，在实际采样时刻拟合基波及直流分量。
                omega = 2 * np.pi * int(name[4:])
                phi = omega * t[400:1200]
                X = np.column_stack((np.cos(phi), np.sin(phi), np.ones(len(phi))))
                a, b, _ = np.linalg.lstsq(X, np.column_stack((ref, speed))[400:1200], rcond=None)[0]
                command, response = a - 1j * b
                gain = response / command
                print(f"  {side:5} 增益 {abs(gain):.3f}，相位 {np.angle(gain, deg=True):.1f}°")
            elif name == "ramp":
                error = np.abs((speed - ref)[100:1100])
                print(f"  {side:5} 平均绝对误差 {error.mean():.3f}，峰值 {error.max():.3f} rad/s")
            else:
                for start, end in ((100, 650), (650, 1200)):
                    segment = speed[start:end]
                    i, j = end - 301, end - 1
                    average = (position[j] - position[i]) / (t[j] - t[i])
                    raw = (position[i+10:end] - position[i:end-10]) / (t[i+10:end] - t[i:end-10])
                    change = ref[start] - ref[start - 1]
                    reached = np.flatnonzero((segment - ref[start - 1]) / change >= .9)
                    t90 = (t[start + reached[0]] - t[start]) * 1000 if reached.size else np.nan
                    print(f"  {side:5} 目标 {ref[start]:5.1f}，计数均速 {average:6.2f}，"
                          f"测速标准差 {speed[i+1:end].std():.2f} rad/s，10 ms 计数差分标准差 {raw.std():.2f} rad/s，"
                          f"首次到 90% 用时 {t90:.1f} ms")


def plot(data, output):
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font = Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf"
    if font.exists():
        font_manager.fontManager.addfont(font)
    plt.rcParams.update({"font.family": ["Noto Sans CJK SC"] if font.exists() else ["sans-serif"],
                         "axes.spines.top": False, "axes.spines.right": False, "axes.unicode_minus": False})
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.2), layout="constrained")
    fig.suptitle("双轮悬空速度闭环   /   1 kHz 板上遥测", fontsize=17)
    for ax, (test, title, start, end) in zip(axes.flat, [
            ("slow", "低速正反转", 60, 1300), ("fast", "±15 rad/s 换向局部", 620, 740),
            ("ramp", "连续加减速", 60, 1160), ("sine20", "20 Hz 正弦跟踪", 500, 710)]):
        q = data[test]
        ix = slice(start, end)
        align_command(q)
        t = (q["time_us"][ix] - q["time_us"][0]) * .001
        for key, color, label in [("left_mrad_s", "#00778c", "左轮"), ("right_mrad_s", "#dd6126", "右轮"),
                                  ("left_ref", "#142235", "目标")]:
            ax.plot(t, q[key][ix] * .001, color=color, label=label,
                    linestyle="--" if label == "目标" else "-", linewidth=1.3)
        ax.set(title=title, xlabel="时间 (ms)", ylabel="角速度 (rad/s)")
        ax.grid(alpha=.18)
        ax.margins(y=.17)
        ax.legend(ncol=3, loc="upper right", fontsize=9, framealpha=.85)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--plot", type=Path)
    args = parser.parse_args()
    data = load(args.csv)
    report(data)
    if args.plot:
        plot(data, args.plot)
