"""双输入 LQI 实车复测。只截完整段，保留中断前后的原始文件。"""

import csv
import numpy as np
import matplotlib.pyplot as plt
from fixed_report import load
from smooth_report import motion
from limit_report import style
from history_dynamics import ROOT, BASE


def save(file, labels, rows):
    with (ROOT / file).open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(labels.split())
        for row in rows:
            w.writerow([round(float(x), 5) if isinstance(x, (float, np.floating)) else x for x in row])


def segments(mask):
    return np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)


def ground():
    style()
    fig, axs = plt.subplots(2, 2, figsize=(12, 7), layout="constrained")
    stats, steps, turns = [], [], []
    trips, drift = [], []
    tx = np.genfromtxt(ROOT / "指令.csv.gz", dtype=None, encoding="utf8", delimiter=",")
    for file in [BASE / "2026-12-16-smooth/final01.csv.gz", *sorted(ROOT.glob("*.csv.gz"))]:
        name = file.name.split(".")[0]
        if name not in ("final01", "gyro", "hold", "body", "verify", "repeat"):
            continue
        q = load(file)
        t = q["time_us"] * 1e-6
        position = (q["left_count"] + q["right_count"]) * np.pi * 26.3 / 4096
        theta = q["pitch_urad"] * 1e-6
        yaw = q["yaw_rate_mrad_s"] * 0.001
        start = np.where(q["mode"] == 0)[0][0]
        u = t - t[start]
        m = (u >= 0) & (u < 1.5)
        axs[0, 0].plot(u[m], theta[m] * 180 / np.pi, label=name)
        active = np.flatnonzero(q["mode"] == 1)
        boot = q["mode"] == 0
        sat = (q["left_mV"] != q["requested_left_mV"]) | (q["right_mV"] != q["requested_right_mV"])
        gaps = np.diff(tx["f0"][tx["f1"] == name]) * 1000
        trips.append(
            [
                name,
                boot.sum(),
                (sat & boot).sum(),
                len(active),
                sat[active].sum(),
                np.median(gaps) if gaps.size else "",
                " ".join(f"{v:.1f}" for v in gaps if v > 300),
            ]
        )
        if not len(active):
            continue
        a = active[0]
        first = np.flatnonzero(q["linear_axis"])[0]
        quiet = (t > t[a] + 2) & (t < min(t[first], t[a] + 8))
        v = np.column_stack([q["left_mV"], q["right_mV"]])
        stats.append(
            [
                name,
                u[a],
                t[active[-1]] - t[a],
                position[start] - position[start:a].min(),
                np.ptp(t[quiet]),
                np.ptp(position[quiet]),
                q["speed_mm_s"][quiet].std(),
                q["target_mm_s"][quiet].std(),
                np.mean(v[quiet].std(axis=0)),
                np.rad2deg(theta[quiet].std()),
                q["wheel_late"][-1],
                q["control_max_us"][-1],
            ]
        )
        axs[0, 1].plot(t[quiet] - t[a], position[quiet] - np.mean(position[quiet]), label=name)
        # 按整段零输入统计，略去松杆和换向后的前 2 秒。
        for i, j in segments(
            (q["mode"] == 1) & (q["linear_axis"] == 0) & (q["yaw_axis"] == 0) & (q["action"] != "link_gap")
        ):
            m = (t > t[i] + 2) & (t <= t[j - 1])
            if t[j - 1] - t[i] > 7:
                drift.append(
                    [
                        name,
                        t[i],
                        np.ptp(t[m]),
                        np.ptp(position[m]),
                        np.std(q["target_mm_s"][m]),
                        np.rad2deg(theta[m].std()),
                        np.max(np.diff(t[m])),
                    ]
                )
        for i, j in segments(q["action"] == "probe"):
            row = motion(q[i - 1 : j])
            if row:
                steps.append([name, *row])
                axs[1, 0].plot(t[i:j] - t[i], q["body_mm_s"][i:j], label=name)
        turn_id = 0
        for i, j in segments(np.isin(abs(q["yaw_axis"]), [142, 260])):
            sg = -np.sign(q["yaw_axis"][i])
            m = (t >= t[i]) & (t < t[j] + 1.0)
            turns.append(
                [
                    name,
                    q["yaw_axis"][i],
                    t[j] - t[i],
                    sg * yaw[i:j].mean(),
                    max(sg * yaw[i:j]),
                    sg * np.trapezoid(yaw[m], t[m]),
                    np.max(np.diff(t[m])),
                ]
            )
            if q["yaw_axis"][i] == -142:
                turn_id += 1
                axs[1, 1].plot(t[m] - t[i], yaw[m], label=name if turn_id == 1 else f"{name} #{turn_id}")
    for ax, label in zip(
        axs.flat,
        [
            "自主起身 · 俯仰角 (°)",
            "首次零杆 · 轮程去均值 (mm)",
            "纵向阶跃 · 估计车身速度 (mm/s)",
            "转向 −142 · 偏航角速度 (rad/s)",
        ],
    ):
        ax.set(xlabel="时间 (s)", title=label)
        ax.legend(fontsize=8)
    fig.savefig(ROOT / "实车对照.png", dpi=145)
    plt.close(fig)
    save(
        "平衡.csv",
        "版本 起身s 平衡s 起身反向mm 起身后零杆统计s 轮程峰峰mm 轮速σ 目标σ 两轮电压σ均值mV 俯仰σ度 迟交 开机最大周期us",
        stats,
    )
    save(
        "操控.csv",
        "版本 起步ms 换向ms 松杆最大同向mm 起停峰值mrad每秒 换向峰值mrad每秒 目标峰值mm每秒 轮速峰值mm每秒 最大帧间隔ms",
        steps,
    )
    save("分配.csv", "轮次 起身帧 起身限幅帧 平衡帧 平衡限幅帧 发令中位ms 大于300ms的间隔ms", trips)
    save("零杆分段.csv", "轮次 片段起点s 统计时长s 轮程峰峰mm 轮速目标σ 俯仰σ度 最大帧间隔s", drift)
    save("偏航.csv", "版本 横轴 给杆s 同向均值 同向峰值 至松杆后1秒积分rad 最大帧间隔s", turns)


def profile():
    style()
    names = {
        "pre": "基准",
        "post": "迁移串口",
        "single": "仅独占",
        "flag": "校验零点",
        "adc": "重分配 DMA",
        "end": "定稿",
    }
    phase = ["文本", "二进制", "静默", "附加载荷", "空闲探测"]
    rows, tasks, data = [], [], []
    for name, label in names.items():
        for line in (ROOT / (name + ".txt")).read_text().splitlines():
            z = line.split()
            if z[0] == "RESULT":
                stage = int(z[1])
                mode = phase[stage]
                us = int(z[3])
                late, clate = int(z[11]), int(z[13])
                long, short = int(z[19]), int(z[20])
                if stage == 4:
                    for cpu in (0, 1):
                        ticks = int(z[24 + cpu])
                        tasks.append(
                            [label, mode, cpu, "空闲工作量下界", ticks / 240, ticks / 240 / 50000, ""]
                        )
            elif z[0] == "H" and len(z) == 8:
                key = z[1]
                n, total, p50, p99, p999, maximum = map(int, z[2:])
                div = 240 if key in ("ISR", "entry", "compute") else 1
                rows.append(
                    [label, mode, key, n, total / n / div, p50 / div, p99 / div, p999 / div, maximum / div]
                )
                if key == "entry":
                    data.append(
                        [
                            label,
                            mode,
                            n,
                            late,
                            clate,
                            long,
                            short,
                            p99 / div,
                            maximum / div,
                            50 - maximum / div,
                        ]
                    )
            elif z[0] == "T" and len(z) >= 5:
                tasks.append([label, mode, z[1], " ".join(z[4:]), int(z[2]), int(z[2]) * 100 / us, z[3]])
    save("开销.csv", "阶段 负载 测量对象 样本数 均值us P50桶上界 P99桶上界 P999桶上界 最大us", rows)
    save("任务.csv", "阶段 负载 核 任务 统计时间us 单核占比 栈余量B", tasks)
    save(
        "截止.csv",
        "阶段 负载 更新 微秒迟交 周期迟交 长间隔 短间隔 入口P99桶上界us 最慢入口us 最小入口预算us",
        data,
    )
    fig, ax = plt.subplots(1, 2, figsize=(11, 4), layout="constrained")
    for panel, key, title in zip(
        ax, ["entry", "control"], ["到 FOC 采相位时的延迟", "1 kHz 控制计算墙钟时间"]
    ):
        for m in phase[:3]:
            r = [x for x in rows if x[1] == m and x[2] == key]
            panel.plot([x[0] for x in r], [x[6] for x in r], "o-", label=m)
        panel.set(title=title, ylabel="P99 直方图桶上界 (µs)")
        panel.tick_params(axis="x", rotation=20)
        panel.legend()
    fig.savefig(ROOT / "实时对照.png", dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    ground()
    profile()
