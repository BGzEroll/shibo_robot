"""复算地面小信号电压辨识。phase 101 为同向，102 为差动，独立扰动每 50 ms 更新。"""
from pathlib import Path

import numpy as np

from check_lqr import mechanics


def estimate(data, phase, key, model_row):
    rows = data[data["phase"] == phase]
    times, indices = np.unique(rows["time_us"] * 1e-6, return_index=True)
    grid = np.arange(times[0] + 0.01, times[-1] - 0.01, 0.01)

    def sample(name):
        return np.interp(grid, times, rows[name][indices])

    direction = 1 if phase == 101 else -1
    motor_V = (sample("left_mV") + direction * sample("right_mV")) * 0.0005
    controller_V = (sample("requested_left_mV") + direction * sample("requested_right_mV")) * 0.0005
    injection = motor_V - controller_V
    speed = sample("speed_mm_s") * 0.001
    yaw = sample("yaw_rate_mrad_s") * 0.001
    wheel_speed = (speed if phase == 101 else -0.0571 * yaw) / 0.0263
    A, B = mechanics(0.048)
    response = sample(key) * 0.001
    pitch = sample("pitch_urad") * 1e-6
    results = []
    for start, end in [(0, len(grid)), (0, len(grid)//2), (len(grid)//2, len(grid))]:
        i = np.arange(start + 6, end - 6)

        def mean_30ms(x, offset):
            return sum(np.interp(i + offset + j, np.arange(len(x)), x) for j in range(3)) / 3

        acceleration = (response[i+3] - response[i]) / 0.03 - A[model_row, 0] * mean_30ms(pitch, 0)
        # 100 Hz 遥测按半拍对齐电压及传感器响应，同时拟合动摩擦和常量偏置。
        effective_V = mean_30ms(motor_V - 0.0634 * wheel_speed, -0.5)
        friction = mean_30ms(np.tanh(wheel_speed / 1.5), -0.5)
        X = np.column_stack([np.ones(len(i)), effective_V, friction])
        Z = np.column_stack([np.ones(len(i)), mean_30ms(injection, -0.5),
                             mean_30ms(injection, -2.5), mean_30ms(injection, -4.5), friction])
        predicted = Z @ np.linalg.lstsq(Z, X, rcond=None)[0]
        coefficient = np.linalg.lstsq(predicted, acceleration, rcond=None)[0][1]
        results.append(coefficient / (B[model_row, 0] + direction * B[model_row, 1]))
    return results


if __name__ == "__main__":
    path = Path(__file__).resolve().parents[2] / "measurements/2026-12-06-voltage-identification.csv.gz"
    data = np.genfromtxt(path, delimiter=",", names=True)
    for phase, key, row in [(101, "pitch_rate_mrad_s", 1), (101, "speed_mm_s", 2), (102, "yaw_rate_mrad_s", 3)]:
        gains = estimate(data, phase, key, row)
        print(f"{key} 等效输入增益（全段 / 前半段 / 后半段）", np.round(gains, 5), "N·m/V")
