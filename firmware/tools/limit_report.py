"""按实际烧录轮次和每轮单独计算，区分指令跟踪与位置基波求导。"""
import csv
import re
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib import font_manager
from rack_report import runs, summary, sweep, band

ROOT = Path(__file__).resolve().parents[2] / "measurements" / "2026-12-15-limits"
SIDES = ("left", "right")


def style():
    font = Path.home()/".local/share/fonts/NotoSansCJKsc-Regular.otf"
    if font.exists():
        font_manager.fontManager.addfont(str(font))
    plt.rcParams.update({"font.family": "Noto Sans CJK SC", "axes.unicode_minus": False,
                         "axes.grid": True, "grid.alpha": .23, "axes.spines.top": False,
                         "axes.spines.right": False})


def table(name, header, rows):
    with (ROOT/name).open("w", newline="") as out:
        w = csv.writer(out, lineterminator="\n")
        w.writerow(header.split())
        for row in rows:
            w.writerow([round(float(v), 5) if isinstance(v, (float, np.floating)) else v for v in row])


def timing(path):
    stats = {}
    prev = dict.fromkeys(["pi", "updates", "late", "missed", "cycles", "short", "gap", "early"], 0)
    group = ""
    for line in path.read_text().splitlines():
        if line.startswith("GROUP "):
            group = line.split()[1]
        if line.split(" ")[0] in ("CPU", "ENTRY", "LATCH", "SLACK", "PROFILE", "SENSOR", "ADC"):
            if line.startswith("SLACK"):
                line = line.replace("late=", "cyclesLate=")
            stats.update({k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", line)})
        data = re.search(r"DATA ([-0-9 ]+)$", line)
        if data and len(data[1].split()) == 11:
            fields = list(map(int, data[1].split()))
            stats.update(updates=fields[2], late=fields[3])
            stats["cycles"] = stats.get("cyclesLate", 0)
            diffs = [stats[k]-prev[k] if k in stats and prev[k] is not None else "" for k in prev]
            prev = {k: stats.get(k) for k in prev}
            dt = stats.get("elapsed", 0)*1e-6
            yield [path.parent.name if group else path.stem, group, *diffs, *fields[4:9],
                   *(stats.get(k, "") for k in ("p99", "p999", "worst_age", "retry", "overflows")),
                   *(stats[k]/dt if dt and k in stats else "" for k in ("l", "r", "imu", "frames"))]
            stats.clear()


def extra(d, side):
    out = []
    for k, i, j in [("fast", 650, 740), ("ramp", 100, 1100), ("turn", 650, 740)]:
        if k not in d:
            out.extend([np.nan]*3)
            continue
        q = d[k]
        speed, ref = [q[side+s]*.001 for s in ("_mrad_s", "_ref")]
        err = speed-ref
        sat = q[side+"_mV"] != q[side+"_request_mV"]
        out.extend([np.sqrt(np.mean(err[i:j]**2)), sat[i:j].sum(), speed[1340:1490].std()])
    return out


def process():
    rows, tones, adc, timings, curves = [], [], [], [], {}
    for log in sorted(ROOT.glob("*/run.log")):
        t = log.read_text()
        timings.extend(timing(log))
        if "'spin': True" not in t:
            continue
        for path in sorted(log.parent.glob("*.csv.gz")):
            if "'tests': ['y']" in t:
                continue
            d = runs(path)
            if not d:
                continue
            key = path.name.split(".")[0]
            case = path.parent.name
            if "bus" in d:
                q = d["bus"]
                u, v = q["frame_mV"], q["bus_mV"]
                gaps = np.diff(q["frames16"]) % 65536
                adc.append([case, key, u.min(), u.max(), v.min(), v.max(),
                            u[350:600].std(), v[350:600].std(), q["age_us"].max(),
                            (gaps == 0).sum(), (gaps > 1).sum()])
                continue
            for row in summary(key, d):
                side = row[1]
                vals = row[2:11]+[np.nan]*max(0, 11-len(row))
                if "multi" in d:
                    g = np.array(row[11:]).reshape(-1, 4)
                    vals += [g[:, 2].max(), *g[4]]
                    curves.setdefault(case, {}).setdefault(key, []).append(vals)
                else:
                    vals += [np.nan]*5
                rows.append([case, key, side, *vals, *extra(d, side),
                             min(q["bus_mV"].min() for q in d.values()),
                             max(q["bus_mV"].max() for q in d.values())])
                if any(k.startswith("sine") for k in d):
                    f, g, h = sweep(d, side)
                    for hz, a, b in zip(f, g, h):
                        tones.append([case, key, side, hz, abs(a), np.angle(a, deg=True),
                                      abs(b), np.angle(b, deg=True), band(f, h)])
    for path in sorted(ROOT.glob("*.log")):
        timings.extend(timing(path))
    table("执行.csv", "轮次 参数 PI次数 更新数 微秒迟交 快照回退 周期迟交 入口不足15us 装载间隔长 装载间隔短 "
          "累计最小裕量us 累计最大间隔us 累计均值周期 累计最大周期 右最大us P99周期 P999周期 最坏点距tick周期 "
          "重试 ADC溢出 左Hz 右Hz IMUHz DMAHz", timings)
    table("逐轮.csv", "轮次 参数 轮 低速σ 低速差分σ 低速偏差 稳速σ 稳速差分σ 稳速偏差 多频RMSE "
          "测速带宽 计数带宽 计数增益峰值 测速40增益 测速40相位 计数40增益 计数40相位 "
          "换向RMSE 换向限压样本 换向后零速σ 斜坡RMSE 斜坡限压样本 斜坡后零速σ "
          "差动RMSE 差动限压样本 差动后零速σ 母线最小mV 母线最大mV", rows)
    table("单频.csv", "轮次 参数 轮 Hz 测速增益 测速相位 计数增益 计数相位 计数带宽", tones)
    table("母线.csv", "轮次 参数 帧最低 帧最高 调制最低 调制最高 帧σ 调制σ 最大帧龄us 重复帧 跳帧", adc)
    return curves


def chart(curves):
    fig, axs = plt.subplots(2, 2, figsize=(10, 6), layout="constrained")
    for case, color in [("A10", "#006a70"), ("A20", "#d16824")]:
        if case not in curves:
            continue
        y = np.array([np.mean(curves[case][f"p{k}k42i2"], axis=0) for k in (1, 2, 5, 10)])
        for ax, i, label in zip(axs.flat, (1, 8, 9, 13),
                                ("低速位置差分 σ (rad/s)", "计数带宽 (Hz)", "计数增益峰值", "40 Hz 计数相位 (°)")):
            ax.plot(["1", "2", "5", "10"], y[:, i], "o-", color=color, label=case[1:]+" kHz FOC")
            ax.set(xlabel="速度环 (kHz)", title=label)
    axs[0, 0].legend()
    fig.suptitle("悬空双轮均值 · SF3 / 新周期表 / Kp 42 / Ki 2")
    fig.savefig(ROOT/"频率对照.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    style()
    chart(process())
