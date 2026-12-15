"""按实转增益重算固定腿五状态反馈，并直接编译真实控制器执行原测试。"""

from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import numpy as np
from scipy.linalg import solve_continuous_are
from lqi_report import ROOT, table


R_SCALE = 6.0


def feedback(k, position=0.046, body=20.0, r_scale=R_SCALE):
    kp, kv, ki = k / 128 / 0.0263, (k + 489 / 64) / 128 / 0.0263, (2e6 / 262144) / 0.0263
    p, b, h, g, drag = 186, 44.5, 0.073, 5.2, 2.2
    a = np.array(
        [
            [0, 1, 0, 0, 0],
            [p, 0, b * (drag + kp), 0, -b],
            [g - h * p, 0, -h * b * (drag + kp), 0, h * b],
            [0, 0, 1, 0, 0],
            [0, 0, -ki, 0, 0],
        ]
    )
    u = np.array([[0, -b * kv, h * b * kv, 0, ki]]).T
    # 第四状态是轮速误差积分，最后一项为两轮速度 PI 的共模积分电压。
    # 在原坐标中惩罚车身速度 v+hω，避免叠加第二个独立的速度补偿。
    body_axis = np.array([0, h, 1, 0, 0])
    q = np.diag(np.array([0.1, 1, 0.25, position, 2.0]) ** -2) + body**2 * np.outer(body_axis, body_axis)
    r = np.array([[r_scale / 0.095**2]])
    k = -u.T @ solve_continuous_are(a, u, q, r) / r
    return k[0], np.linalg.eigvals(a + u @ k)


def header(rate, kl, kr, position=0.046, body=20.0):
    k, _ = feedback((kl + kr) / 2, position, body)
    return f"""#pragma once

// tools/ground_candidate.py 生成。比例分母 128，按两轮平均增益重算固定腿反馈。
namespace wheel
{{
    constexpr unsigned pi_khz = {rate};
    constexpr int left_kp = {kl}, right_kp = {kr};
    constexpr float pitch_gain = {k[0]:.6f}f, rate_gain = {k[1]:.6f}f;
    constexpr float speed_gain = {k[2]:.6f}f, position_gain = {k[3]:.6f}f, integral_gain = {k[4]:.6f}f;
}}
"""


def evaluate(name, position, body):
    rate, kl, kr = 5, 46, 49
    k, poles = feedback((kl + kr) / 2, position, body)
    with TemporaryDirectory() as tmp:
        dest = Path(tmp) / "controller"
        dest.mkdir()
        for path in Path("main/controller").glob("*"):
            if not path.is_file():
                continue
            code = path.read_text()
            (dest / path.name).write_text(code)
        (dest / "wheel_gains.h").write_text(header(rate, kl, kr, position, body))
        metrics = []
        for test in ["speed_balance_test", "handling_test"]:
            binary = Path(tmp) / test
            subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-O2",
                    "-I" + tmp,
                    "-Imain",
                    "-Itests/stubs",
                    "tests/" + test + ".cpp",
                    dest / "balance.cpp",
                    dest / "wheel_speed.cpp",
                    "-o",
                    binary,
                ],
                check=True,
            )
            proc = subprocess.run(
                [binary] + (["--extended"] if test == "handling_test" else []), capture_output=True, text=True
            )
            if proc.returncode:
                print(name, test, proc.stderr)
                return [name, position, body, *k, max(poles.real), test + "失败"]
            if test == "handling_test":
                vals = np.array(
                    [
                        list(map(float, s.split()))
                        for s in proc.stdout.splitlines()
                        if len(s.split()) == 13 and s[0].isdigit()
                    ]
                )
                metrics = [
                    len(vals),
                    np.median(vals[:, 5] - vals[:, 4]),
                    vals[:, 6].max(),
                    vals[:, 10].max(),
                    vals[vals[:, 1] == 3, 12].max(),
                ]
        return [name, position, body, *k, max(poles.real), "通过", *metrics]


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    cases = {
        "original": (0.05, 0.0),
        "A": (0.08, 12.0),
        "B": (0.09, 16.0),
        "C": (0.07, 19.0),
        "D": (0.052, 14.0),
        "E": (0.046, 20.0),
    }
    parser.add_argument("--select", choices=cases)
    args = parser.parse_args()
    if args.select:
        Path("main/controller/wheel_gains.h").write_text(header(5, 46, 49, *cases[args.select]))
        raise SystemExit
    table(
        "权重对照.csv",
        "方案 位置尺度 车速权重平方根 倾角 角速度 轮速 位置 积分 最慢极点 结果 工况数 中位前滑mm 最大回退mm 最大倾角度 持续负载末端最大误差mm",
        [evaluate(name, *args) for name, args in cases.items()],
    )
