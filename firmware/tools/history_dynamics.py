"""从固定腿原始 IMU + 轮速 PI 试车拟合短窗口增量，按整车轮次留出。"""

from pathlib import Path
import csv
import numpy as np
from fixed_report import load

BASE = Path(__file__).resolve().parents[2] / "measurements"
ROOT = BASE / "2026-12-16-unified"


def samples(path, width):
    q = load(path)
    ok = (
        (q["mode"] == 1)
        & (q["left_mV"] == q["requested_left_mV"])
        & (q["right_mV"] == q["requested_right_mV"])
    )
    dt = np.diff(q["time_us"]) * 1e-6
    valid = ok[:-1] & ok[1:] & (abs(dt - 0.01) < 0.001)
    i = np.flatnonzero(np.convolve(valid.astype(int), np.ones(width), mode="valid") == width)

    def mean(y):
        return np.mean([y[i + j] for j in range(width)], axis=0)

    def gradient(y):
        return (y[i + width] - y[i]) / (width * 0.01)

    speed, w, r, l_v, r_v, offset = [
        q[k] * 0.001
        for k in "speed_mm_s pitch_rate_mrad_s yaw_rate_mrad_s left_mV right_mV equilibrium_mrad".split()
    ]
    tilt = q["pitch_urad"] * 1e-6 - offset
    diff = (q["right_count"] - q["left_count"]) * (0.0263 * np.pi / 4096)
    return np.column_stack(
        [
            mean(tilt),
            mean((l_v + r_v) / 2),
            mean(speed),
            gradient(w),
            gradient(speed),
            mean((r_v - l_v) / 2),
            mean(r),
            gradient(r),
            gradient(diff),
            mean(np.tanh(r / 0.12)),
            mean(np.tanh(speed / 0.025)),
        ]
    )


def main():
    train = [BASE / "2026-12-15-lqi" / (k + ".csv.gz") for k in ["e02", "e03", "e04"]]
    test = [BASE / "2026-12-15-lqi/e05.csv.gz", BASE / "2026-12-16-smooth/final01.csv.gz"]
    rows = []
    for width in [3, 5, 8]:
        sets = [np.concatenate([samples(p, width) for p in files]) for files in (train, test)]
        for name, idx, yidx in [
            ("俯仰", [0, 1, 2], 3),
            ("车身", [0, 3], 4),
            ("偏航", [5, 6], 7),
            ("转向摩擦", [5, 6, 9], 7),
            ("电压摩擦", [1, 2, 10], 3),
            ("轮差", [6], 8),
        ]:
            X, Y = [], []
            for q in sets:
                mask = abs(q[:, 6]) > 0.08 if name in ("偏航", "轮差", "转向摩擦") else abs(q[:, 2]) > 0.025
                X.append(q[mask][:, idx])
                Y.append(q[mask, yidx])
            k = np.linalg.lstsq(X[0], Y[0], rcond=None)[0]
            err = [np.sqrt(np.mean((x @ k - y) ** 2)) for x, y in zip(X, Y)]
            rows.append(
                [
                    name,
                    width * 10,
                    len(Y[0]),
                    len(Y[1]),
                    *k,
                    *([""] * (3 - len(k))),
                    *err,
                    np.sqrt(np.mean(Y[1] ** 2)),
                ]
            )
    with (ROOT / "历史拟合.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow("状态 窗宽ms 训练窗 验证窗 系数1 系数2 系数3 训练RMSE 验证RMSE 验证零预测RMSE".split())
        w.writerows(rows)

    with (ROOT / "对齐残差.csv").open("w") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["记录", "h", *[str(i) + "ms" for i in range(8)]])
        for filename in ["e02", "e03", "e04", "e05", "final01"]:
            q = load(
                BASE
                / ("2026-12-15-lqi" if filename[0] == "e" else "2026-12-16-smooth")
                / (filename + ".csv.gz")
            )
            good = (
                (q["mode"] == 1)
                & (q["left_mV"] == q["requested_left_mV"])
                & (q["right_mV"] == q["requested_right_mV"])
            )
            t = q["time_us"] * 1e-6
            v, w = q["speed_mm_s"] * 0.001, q["pitch_rate_mrad_s"] * 0.001
            theta = q["pitch_urad"] * 1e-6 - q["equilibrium_mrad"] * 0.001
            i = np.where((np.convolve(good, np.ones(4), "valid") == 4) & (t[3:] - t[:-3] < 0.031))[0] + 1
            i = i[np.abs(w[i]) > 0.12]
            for h in [0.063, 0.073]:
                d = []
                for lag in range(8):
                    a = np.interp(t - lag * 0.001, t, v) + h * w
                    e = a[i + 1] - a[i] - 5.2 * (theta[i] + theta[i + 1]) * 0.005
                    d.append(round(np.sqrt(np.mean(e * e)) * 1000, 2))
                writer.writerow([filename, h, *d])


if __name__ == "__main__":
    main()
