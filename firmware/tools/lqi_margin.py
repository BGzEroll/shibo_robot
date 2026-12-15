"""1 ms 采样、500 Hz IMU 保持、轮速低通和电压滞后的局部稳定性检查。"""

import numpy as np
from ground_candidate import solve
from screen_lqi import cases, out
import csv


def cycle(s, delay, plant, k, method, phase):
    # 每行是一项状态，每列是一条独立初值轨迹。
    p, b, h, g, drag = plant
    a, w, v, pos, i, volt, filt, speed, body, offset, last = s[:11]
    theta = s[11 + delay + phase]
    rate = s[19 + delay + phase]
    past = s[27 + 3]
    angle = theta + (0.003 + 0.001 * phase) * rate
    acc = 5.2 * (angle - offset)
    innov = past + 0.073 * rate + 0.004 * acc - body
    body = body + 0.001 * (acc + 18 * innov)
    offset = offset - 0.001 * 81 / 5.2 * innov
    vv = speed
    if method == "对齐":
        vv = body - 0.073 * rate
    if method == "重建":
        rate = (body - speed) / 0.073
    cmd = k[0] * (angle - offset) + k[1] * rate + k[2] * vv + k[3] * pos + k[4] * i
    # 额外一拍执行延迟，轮端使用当前速度测量，忽略静摩擦和周期项。
    target = last
    u = ((47.5 + 489 / 64) * target - 47.5 * speed) / 128 / 0.0263 + i
    volt = volt + 0.4 * (u - volt)
    i = i + 0.001 * (2e6 / 262144) / 0.0263 * (target - speed)
    wa = p * a - b * (volt - drag * v)
    vn = v + 0.001 * (g * a - h * wa)
    f = filt + 0.5263 * (vn - filt)
    r = s.copy()
    r[:11] = [
        a + 0.001 * w,
        w + 0.001 * wa,
        vn,
        pos + 0.001 * v,
        i,
        volt,
        f,
        speed + 0.5263 * (f - speed),
        body,
        offset,
        cmd,
    ]
    r[11:19] = [a, *s[11:18]]
    r[19:27] = [w, *s[19:26]]
    r[27:31] = [speed, *s[27:30]]
    return r


def main():
    plants = [
        (186, 44.5, 0.073, 5.2, 2.2),
        (158, 48, 0.061, 5.1, 2.2),
        (248, 68.6, 0.05455, 5.43, 2.41),
        (180, 30, 0.075, 5.1, 2.4),
    ]
    with (out / "时延极点.csv").open("w") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow("权重 角速路径 模型 角速样本滞后ms 每毫秒谱半径 振荡频率Hz".split())
        for name, par in cases.items():
            k = solve(par)[-1][0, :5]
            for method in ("直接", "对齐", "重建"):
                for j, plant in enumerate(plants):
                    for ms in (3, 4, 5, 6, 7):
                        z = np.eye(31)
                        for phase in (0, 1):
                            z = cycle(z, ms - 1, plant, k, method, phase)
                        poles = np.linalg.eigvals(z)
                        pole = max(poles, key=abs)
                        writer.writerow(
                            [
                                name,
                                method,
                                j,
                                ms,
                                abs(pole) ** 0.5,
                                abs(np.angle(pole)) / (0.002 * 2 * np.pi),
                            ]
                        )


if __name__ == "__main__":
    main()
