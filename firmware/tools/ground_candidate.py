"""固定腿双输入离散 LQI。长度 m，角度 rad，时间 s，电压 V。"""

from pathlib import Path
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

DT = 0.001
NOMINAL = (186, 44.5, 0.073, 5.2, 2.2, 13, 5.3)
WIDTH = 0.1142
# 俯仰、角速、轮速、位置、共模积分、车速投影的权重平方根、Rc 倍率
LONG = (0.09, 1, 0.30, 0.030, 2.5, 20, 6)
# 偏航角速、航向、差模积分、差模输出
YAW = (0.46, 0.22, 4, 0.035)
# 稳态转向需要的差模 PI 电压扣除速度前馈。单位 V/(rad/s)。
YAW_I = NOMINAL[6] / NOMINAL[5] - 489 / 8192 / 0.0263 * WIDTH / 2


def model(plant=NOMINAL):
    p, b, h, g, drag, by, dy = plant
    kp, kv, ki = 47.5 / 128 / 0.0263, (47.5 + 489 / 64) / 128 / 0.0263, (2e6 / 262144) / 0.0263
    a = np.zeros((8, 8))
    u = np.zeros((8, 2))
    a[0, 1] = a[3, 2] = a[6, 5] = 1
    a[1, :5] = [p, 0, b * (drag + kp), 0, -b]
    a[2] = -h * a[1]
    a[2, 0] += g
    a[4, 2] = -ki
    u[:5, 0] = [0, -b * kv, h * b * kv, 0, ki]
    a[5, 5:] = [-dy - by * kp * WIDTH / 2, 0, by]
    a[7, 5] = -ki * WIDTH / 2
    u[5:, 1] = [by * kv, 0, ki]
    return a, u


def solve(long=LONG, yaw=YAW, plant=NOMINAL):
    a, u = model(plant)
    axis = np.array([0, plant[2], 1, 0, 0, 0, 0, 0])
    q = np.diag(np.array([*long[:5], *yaw[:3]]) ** -2.0) + long[5] ** 2 * np.outer(axis, axis)
    r = np.diag([long[6] / 0.095**2, 1 / yaw[3] ** 2])
    ad, bd = cont2discrete((a, u, None, None), DT)[:2]
    s = solve_discrete_are(ad, bd, q, r)
    k = -np.linalg.solve(r + bd.T @ s @ bd, bd.T @ s @ ad)
    return ad, bd, q, r, k


def header(k):
    return f"""#pragma once

// tools/ground_candidate.py 生成。两行分别为共模与差模的非零列。
namespace wheel
{{
    constexpr unsigned pi_khz = 5;
    constexpr int left_kp = 46, right_kp = 49;
    constexpr float pitch_gain = {k[0, 0]:.7f}f, rate_gain = {k[0, 1]:.7f}f;
    constexpr float speed_gain = {k[0, 2]:.7f}f, position_gain = {k[0, 3]:.7f}f, integral_gain = {k[0, 4]:.7f}f;
    constexpr float yaw_integral_ref = {YAW_I:.7f}f;
    constexpr float yaw_gain = {k[1, 5]:.7f}f, heading_gain = {k[1, 6]:.7f}f, diff_gain = {k[1, 7]:.7f}f;
}}
"""


if __name__ == "__main__":
    ad, bd, q, r, k = solve()
    Path("main/controller/wheel_gains.h").write_text(header(k))
    a, b = model()
    target = Path("../measurements/2026-12-16-unified/矩阵.txt")
    with target.open("w") as f:
        for name, m in zip(("A", "B", "Ad", "Bd", "Q", "R", "K"), (a, b, ad, bd, q, r, k)):
            print(name, file=f)
            np.savetxt(f, np.where(abs(m) < 1e-11, 0, m), fmt="%.10g")
    print(k, np.linalg.eigvals(ad + bd @ k))
