"""偏航权重筛选。两方向、两种幅度与三个等效偏航模型，保留原经验反馈作对照。"""

import csv
import numpy as np
from screen_lqi import out
from ground_candidate import WIDTH, solve, YAW, YAW_I


def sweep():
    rows = []
    for name, weights in [
        ("原版", None),
        ("柔和", (0.8, 0.22, 4, 0.035)),
        ("近原版", (0.46, 0.22, 4, 0.035)),
        ("强锁向", (0.48, 0.15, 5, 0.04)),
        ("选定", YAW),
    ]:
        k = solve(yaw=weights)[-1][1, 5:] if weights else (-0.035, -0.16, 0.0)
        for gain, damping in [(8, 4), (13, 5.3), (20, 8)]:
            for target in [0.194, 1.18, -0.194, -1.18]:
                r = heading = integral = 0.0
                v = [0.0] * 5
                values = []
                for ms in range(2000):
                    ref = target if ms < 520 else 0.0
                    z = v[0]
                    heading += (z - ref) * 0.001
                    # 无打滑，使用 1 ms 步长近似 5 kHz PI，只评估小信号响应。
                    u = (
                        WIDTH * 0.5 * ref
                        + k[0] * (z - ref)
                        + k[1] * heading
                        + k[2] * (integral - (YAW_I * ref if name == "选定" else 0.0))
                    )
                    e = u - WIDTH * 0.5 * r
                    voltage = 47.5 / 128 / 0.0263 * e + 489 / 8192 / 0.0263 * u + integral
                    integral += 0.001 * (2e6 / 262144) / 0.0263 * e
                    r += 0.001 * (gain * voltage - damping * r)
                    v = v[1:] + [r]
                    values.append((r, u, heading, voltage))
                y, u, h, w = np.array(values).T
                rows.append(
                    [
                        name,
                        gain,
                        damping,
                        target,
                        *k,
                        np.argmax(y / target > 0.9),
                        max(y / target),
                        max(abs(u)),
                        max(abs(w)),
                        h[-1],
                        np.std(y[1100:]),
                    ]
                )
    with (out / "偏航筛选.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            "权重 输入系数 阻尼 目标rad每秒 K6 K7 K8 九成时间ms 峰值比例 峰值指令 峰值电压 末端航向误差rad 松杆后波动".split()
        )
        w.writerows(rows)


if __name__ == "__main__":
    sweep()
