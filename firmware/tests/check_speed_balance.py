"""复算固定腿纵向速度反馈增益。仅检查线性工作点，含延迟与饱和的仿真在 speed_balance_test.cpp。"""
import numpy as np
from scipy.linalg import solve_continuous_are


def model(p=186, b=44.5, h=0.073, g=5.2, k=2.2):
    # x = [俯仰角, 角速度, 轮缘速度, 行程减目标, 平均积分电压]，u 为目标轮缘速度。
    # U = kv*u - kp*v + I,  I' = ki*(u-v)
    # w' = p*theta - b*(U-k*v),  v' = g*theta - h*w'
    kp, kv, ki = np.array([30/128, 34/128, 7.629]) / 0.0263
    a = np.array([
        [0, 1, 0, 0, 0],
        [p, 0, b*(k+kp), 0, -b],
        [g-h*p, 0, -h*b*(k+kp), 0, h*b],
        [0, 0, 1, 0, 0],
        [0, 0, -ki, 0, 0],
    ])
    return a, np.array([0, -b*kv, h*b*kv, 0, ki])[:, None]


if __name__ == "__main__":
    A, B = model()
    Q = np.diag(1 / np.square([0.1, 1, 0.25, 0.05, 2]))
    R = np.array([[1 / 0.095**2]])
    P = solve_continuous_are(A, B, Q, R)
    K = -np.linalg.solve(R, B.T @ P)
    np.testing.assert_allclose(K, [[2.44735, 0.26615, 2.71901, 1.90, -0.06774]], atol=5e-6)
    print("名义反馈增益", K)
    for params in [(), (248, 68.6, 0.05455, 5.43, 2.41), (180, 30, 0.075, 5.1, 2.4)]:
        A, B = model(*params)
        poles = np.linalg.eigvals(A + B @ K)
        assert poles.real.max() < 0
        print("连续闭环极点", poles.round(2))
