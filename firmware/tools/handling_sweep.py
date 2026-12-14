"""在三版真实控制器上复算固定腿扰动试验。需本地仓库含对应提交。"""

import argparse
import csv
import subprocess
import tempfile
from pathlib import Path

import numpy as np


def build(work, code, test, *flags):
    source = work / "balance.cpp"
    source.write_text(code)
    exe = work / "simulate"
    # 比较旧版时也需要输出超过新版回退阈值的样本。常规测试始终启用断言。
    subprocess.run(
        [
            "g++",
            *flags,
            "-O2",
            "-std=c++17",
            "-Imain",
            "-Imain/controller",
            "-Itests/stubs",
            f"tests/{test}_test.cpp",
            str(source),
            "main/controller/wheel_speed.cpp",
            "-o",
            str(exe),
        ],
        check=True,
    )
    return exe


def simulate(work, code):
    exe = build(work, code, "handling", "-DNDEBUG")
    rows = subprocess.check_output([exe], text=True).splitlines()
    return rows, np.loadtxt(rows[1:])


def version(ref):
    return subprocess.check_output(["git", "show", ref + ":firmware/main/controller/balance.cpp"], text=True)


def braking(root):
    base = version("5131f30")
    with tempfile.TemporaryDirectory() as folder, (root / "制动筛选.csv").open("w", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(
            [
                "带宽rad每秒",
                "松杆限加速度m每秒方",
                "滑行中位mm",
                "最大回退mm",
                "末段峰速mm每秒",
                "最高俯仰度",
                "起身行驶后靠回归",
            ]
        )
        for w, slew in [(19, None)] + [(w, s) for w in (19, 23, 26, 30) for s in (1.2, 1.45, 1.6)]:
            code = base.replace("bandwidth = 19.0f", f"bandwidth = {w}.0f")
            if slew:
                code = code.replace("const float slew = ", f"const float slew = target == 0.0f ? {slew}f : ")
            work = Path(folder)
            _, a = simulate(work, code)
            exe = build(work, code, "speed_balance")
            test = subprocess.run([exe], check=False, capture_output=True, cwd=folder)
            if test.returncode and b"Assertion" not in test.stderr:
                test.check_returncode()
            writer.writerow(
                [
                    w,
                    slew or "原曲线",
                    *np.round([np.median(a[:, 5] - a[:, 4]), max(a[:, 6]), max(a[:, 9]), max(a[:, 10])], 2),
                    "未通过" if test.returncode else "通过",
                ]
            )


def main(root):
    first = version("e5fa487")
    cases = [("base", version("846597f"), "旧版")]
    for w in (6, 9, 12, 15):
        for gain in (0.7, 0.9, 1.0):
            code = first.replace("pole = 9.0f", f"pole = {w}.0f").replace(
                "0.90f * g.equilibrium", f"{gain}f * g.equilibrium"
            )
            cases.append((f"w{w}k{gain}", code, "初版" if (w, gain) == (9, 0.9) else ""))
    cases.append(("kin", version("5131f30"), "重建"))
    with tempfile.TemporaryDirectory() as folder, (root / "参数筛选.csv").open("w", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(
            [
                "配置",
                "持续扰动回退中位mm",
                "最大回退mm",
                "持续扰动松杆轮程中位mm",
                "末段峰速mm每秒",
                "峰值俯仰度",
            ]
        )
        for name, code, label in cases:
            rows, a = simulate(Path(folder), code)
            if label:
                (root / (label + "仿真.csv")).write_text(
                    "\n".join(line.replace(" ", ",") for line in rows) + "\n"
                )
            b = a[(a[:, 1] == 0) & (a[:, 3] == 0.16)]
            writer.writerow(
                [
                    name,
                    *np.round(
                        [np.median(b[:, 6]), max(a[:, 6]), np.median(b[:, 4]), max(a[:, 9]), max(a[:, 10])], 2
                    ),
                ]
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    root = parser.parse_args().folder
    main(root)
    braking(root)
