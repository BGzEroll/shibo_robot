"""校核实车 LQI 增益、矩阵符号与闭环极点。"""

from pathlib import Path
import sys
import numpy as np

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "tools"))
from ground_candidate import feedback, header

k, poles = feedback(47.5)
assert max(poles.real) < 0
np.testing.assert_allclose(k, [2.677052, 0.329192, 3.587513, 2.065217, -0.050472], atol=6e-7)
assert (root / "main/controller/wheel_gains.h").read_text() == header(5, 46, 49)
print("五状态 LQI 增益、闭环极点和固件参数一致", np.round(poles, 4))
