"""固定腿松杆参数对照。编译一次实际平衡控制器，在临时目录中替换扫描常数。"""

import argparse
import csv
import itertools
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np

PARAMS = ("compensation", "position_gain", "decel", "bw", "damp")


def source(path):
    return subprocess.check_output(["git", "show", f"9b6327e:firmware/{path}"], text=True)


def build(root):
    code = source("main/controller/balance.cpp")
    for key, replacement in [
        ("0.90f * g.equilibrium", "compensation * g.equilibrium"),
        ("1.90f * position_error", "position_gain * position_error"),
        ("const float slew = ", "const float slew = target == 0.0f && decel > 0 ? decel : "),
        ("constexpr float bandwidth = 19.0f;", "const float bandwidth = bw;"),
        ("1.20f * std::clamp(g.body_speed", "damp * std::clamp(g.body_speed"),
    ]:
        assert code.count(key) == 1
        code = code.replace(key, replacement)
    # 仅临时编译的主机模型从环境取值，固件仍为常量。
    params = "".join(
        f'const float {name} = std::strtof(std::getenv("SIM_{name}"), nullptr);\n' for name in PARAMS
    )
    (root / "balance.cpp").write_text("#include <cstdlib>\n" + params + code)
    exe = root / "sim"
    subprocess.run(
        [
            "g++",
            "-O3",
            "-std=c++17",
            "-DNDEBUG",
            "-Imain",
            "-Itests",
            "-Imain/controller",
            "-Itests/stubs",
            "tests/handling_test.cpp",
            root / "balance.cpp",
            "main/controller/wheel_speed.cpp",
            "-o",
            exe,
        ],
        check=True,
    )
    return exe


def main(path):
    grid = list(itertools.product([0.9, 0.96, 1.0], [1.9, 2.5], [0, 1.3, 1.45], [19, 21], [1.2, 1.5]))
    with tempfile.TemporaryDirectory() as work:
        exe = build(Path(work))
        data = []
        for values in grid:
            env = os.environ | {"SIM_" + key: str(value) for key, value in zip(PARAMS, values)}
            rows = subprocess.check_output([exe, "--extended"], env=env, text=True)
            data.append(np.loadtxt(rows.splitlines()[1:]))
    with path.open("w") as out:
        w = csv.writer(out, lineterminator="\n")
        w.writerow(
            [
                "角度补偿",
                "位置增益",
                "松杆限加速度",
                "带宽",
                "阻尼",
                "短滑行中位mm",
                "长滑行中位mm",
                "最大回退mm",
                "末段峰速mm每秒",
                "持续负载末段误差mm",
                "最大俯仰度",
            ]
        )
        for params, a in zip(grid, data):
            w.writerow(
                [
                    *params,
                    *np.round(
                        [
                            np.median((a[:, 5] - a[:, 4])[a[:, 11] == 580]),
                            np.median((a[:, 5] - a[:, 4])[a[:, 11] == 2000]),
                            a[:, 6].max(),
                            a[:, 9].max(),
                            a[a[:, 1] == 3, 12].max(),
                            a[:, 10].max(),
                        ],
                        2,
                    ),
                ]
            )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("path", type=Path)
    main(p.parse_args().path)
