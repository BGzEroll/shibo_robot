"""从悬空速度台架记录拟合随转子位置重复的电压分量。标准输出为 C++ 表。"""
import csv
import gzip
import itertools
from pathlib import Path
import sys

import numpy as np

# 两次独立采样中均出现的机械阶次，单位为每圈周期数。
ORDERS = np.array([12, 14, 28, 36, 48])


def harmonics(angle):
    phase = angle[:, None] * ORDERS
    return np.column_stack((np.cos(phase), np.sin(phase)))


def fit(path, side):
    # 零相位平滑仅用于离线差分。补偿测速滤波与电压响应的相对延时。
    kernel = np.exp(-0.5 * (np.arange(-12, 13) / 3) ** 2)
    kernel /= kernel.sum()
    x, y = [], []
    with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as stream:
        for name, group in itertools.groupby(csv.DictReader(stream), key=lambda r: r["test"]):
            if name == "ramp":
                continue
            rows = list(group)

            def column(field):
                return np.array([float(row[side + field]) for row in rows])

            angle = column("_count") * (2 * np.pi / 4096)
            speed = np.convolve(column("_mrad_s") * 0.001, kernel, "same")
            voltage = np.convolve(column("_mV"), kernel, "same")
            i = np.r_[170:630, 720:1180]  # 不取起步、反向和停止瞬态
            x.append(np.column_stack((speed[i], np.sign(speed[i]), np.gradient(speed)[i] * 1000,
                                      harmonics(angle[i]))))
            y.append(voltage[i - 4])
    gains = np.linalg.lstsq(np.vstack(x), np.concatenate(y), rcond=None)[0]
    # 所选阶次均为偶数，半圈 128 点。只取周期项，去掉速度、摩擦和加速度项。
    return np.rint(harmonics(np.arange(128) * np.pi / 128) @ gains[3:]).astype(int)


if __name__ == "__main__":
    print("// fit_wheel_ripple.py 生成，按车体前向的编码器计数索引，单位 mV。")
    print("static const DRAM_ATTR int16_t ripple_mV[2][128] =\n{")
    for side in ("left", "right"):
        table = fit(Path(sys.argv[1]), side)
        print("    {")
        for row in table.reshape(-1, 16):
            print("        " + ", ".join(map(str, row)) + ",")
        print("    },")
    print("};")
