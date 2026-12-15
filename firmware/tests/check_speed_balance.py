"""核对双输入 LQI 可控性、DARE 残差、符号、结构零和固件常量。"""

from pathlib import Path
import sys
import numpy as np
from scipy.linalg import solve_discrete_are

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "tools"))
from ground_candidate import model, solve, header

a, b = model()
# 对每一模态做 PBH 检查，避免直接拼接高次幂的病态可控性矩阵。
for p in np.linalg.eigvals(a):
    assert np.linalg.matrix_rank(np.c_[p * np.eye(8) - a, b]) == 8
ad, bd, q, r, k = solve()
p = solve_discrete_are(ad, bd, q, r)
np.testing.assert_allclose(p, q + ad.T @ p @ (ad + bd @ k), rtol=1e-7, atol=1e-6)
poles = np.linalg.eigvals(ad + bd @ k)
assert max(abs(poles)) < 1
assert np.max(abs(k[0, 5:])) < 1e-9 and np.max(abs(k[1, :5])) < 1e-9
assert np.all(k[0, :4] > 0) and k[0, 4] < 0 and np.all(k[1, 5:] < 0)
assert (root / "main/controller/wheel_gains.h").read_text() == header(k)
print("双输入 LQI 通过 PBH、DARE、稳定性与固件校核", np.round(poles, 6))
