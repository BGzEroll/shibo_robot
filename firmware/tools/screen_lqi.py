"""运行固件真实平衡和轮速 PI，保持所有原有仿真断言。"""

import csv
from pathlib import Path
import subprocess, tempfile
import numpy as np
from ground_candidate import solve, header, DT, NOMINAL

out = Path("../measurements/2026-12-16-unified")
cases = {
    "oldQ": (0.10, 1, 0.25, 0.046, 2, 20, 6),
    "position": (0.10, 1, 0.25, 0.035, 2, 20, 6),
    "soft": (0.12, 1, 0.28, 0.034, 2, 18, 7),
    "rate": (0.1, 0.75, 0.32, 0.032, 2, 18, 6),
    "hold": (0.09, 1, 0.30, 0.030, 2.5, 20, 6),
    "body": (0.11, 0.85, 0.35, 0.030, 2.5, 23, 7),
    "fast": (0.10, 0.8, 0.25, 0.032, 2.5, 20, 5),
    "mild": (0.12, 0.9, 0.32, 0.032, 2.2, 16, 8),
    "quiet": (0.12, 0.75, 0.36, 0.032, 1.8, 13, 9),
}


def run(label="纵向筛选", plant=NOMINAL, raw=False):
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        c = d / "controller"
        c.mkdir()
        for src in Path("main/controller").iterdir():
            if src.is_file():
                (c / src.name).write_bytes(src.read_bytes())
        if raw:
            # 复现实机首轮角速直接与当拍轮速相加的失败路径，仅改临时主机副本。
            src = c / "balance.cpp"
            text = src.read_text().replace("aligned_speed - ref.wheel_speed", "speed - ref.wheel_speed")
            if plant[2] == 0.065:
                text = (
                    text.replace("0.073", "0.065")
                    .replace("5.2f * (tilt", "5.1f * (tilt")
                    .replace("pole*pole/5.2f", "pole*pole/5.1f")
                )
            src.write_text(text)
        h = header(solve()[-1]).replace("constexpr float", "inline float")
        (c / "wheel_gains.h").write_text(h)
        programs = []
        for name in ("speed_balance_test", "handling_test"):
            code = Path("tests", name + ".cpp").read_text()
            a = code.index("int main(")
            b = code.index("{", a)
            variables = ["pitch_gain", "rate_gain", "speed_gain", "position_gain", "integral_gain"]
            main = "int main(int argc,char **argv){(void)argc;\n" + "".join(
                f"wheel::{v}=atof(argv[{i + 1}]);\n" for i, v in enumerate(variables)
            )
            (d / "run.cpp").write_text("#include <cstdlib>\n" + code[:a] + main + code[b + 1 :])
            exe = d / name
            subprocess.run(
                [
                    "g++",
                    "-O2",
                    "-std=c++17",
                    "-I" + tmp,
                    "-Imain",
                    "-Itests",
                    "-Itests/stubs",
                    d / "run.cpp",
                    c / "balance.cpp",
                    c / "wheel_speed.cpp",
                    "-o",
                    exe,
                ],
                check=True,
            )
            programs.append(exe)
        rows = []
        for name, params in cases.items():
            a, b, q, r, k = solve(params, plant=plant)
            gain = k[0, :5]
            pole = np.log(max(abs(np.linalg.eigvals((a + b @ k)[:5, :5])))) / DT
            row = [name, *params, *gain, pole]
            args = [f"{v:.7f}" for v in gain]
            for program in programs:
                p = subprocess.run([program, *args], capture_output=True, text=True, errors="replace")
                row.append("通过" if not p.returncode else p.stderr.split("Assertion ")[-1].strip())
                if program == programs[1] and not p.returncode:
                    x = np.loadtxt(p.stdout.splitlines()[1:])
                    row.extend(
                        [
                            np.median(x[:, 5] - x[:, 4]),
                            x[:, 6].max(),
                            x[x[:, 1] == 3, 12].max(),
                            x[:, 9].max(),
                            x[:, 10].max(),
                        ]
                    )
            print(name, *row[13:])
            rows.append(row)
        with (out / (label + ".csv")).open("w") as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(
                "名称 角度 角速 轮速 位置 积分 车身 Rc K1 K2 K3 K4 K5 最慢极点 起身 操控 前滑中位mm 回退最大mm 持续负载末误差mm 末段峰速 最大角度".split()
            )
            w.writerows(rows)


if __name__ == "__main__":
    run("直接陀螺65", (186, 44.5, 0.065, 5.1, 2.2, 13, 5.3), True)
    run("直接陀螺73", raw=True)
    run()
